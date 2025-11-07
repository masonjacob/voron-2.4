# revo_pz_probe.py
# Klipper extra for Voron Revo PZ Probe - I2C->UART bridge driver
#
# Supports commands:
#   SET A,BBB,C,D,EEE,FFF,G[,H]
#   SET X
#   STATUS
#   REC TRIG
#   REPORT ADC
#
# G-code / CLI commands provided:
#   REVO_PZ_CMD MSG=<string>              -- send arbitrary command and print response
#   REVO_PZ_STATUS                        -- request STATUS and print parsed settings
#   REVO_PZ_SET_PRESET PRESET=<0-7>       -- same as `SET X`
#   REVO_PZ_SET_FULL ARGS=<commaCSV>      -- full "SET A,BBB,C,D,EEE,FFF,G[,H]"
#   REVO_PZ_REC_TRIG [FNAME=<name>]       -- run REC TRIG, save output (optional)
#   REVO_PZ_REPORT_ADC [FNAME=<name>]     -- run REPORT ADC, save output (optional)
#
# Drop this file into klippy/extras/ and add the [revo_pz_probe] section to printer.cfg.

import logging
import time
import os
import threading

from . import bus

LOG = logging.getLogger(__name__)

class RevoPZProbe:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcmd = self.printer.lookup_object('gcode')
        # build I2C handle: this expects MCU I2C bus helper in Klipper
        self.i2c = bus.MCU_I2C_from_config(config, default_addr=0x40)
        self.address = config.getint('i2c_address', 0x40)
        self.read_len = config.getint('read_len', 128)
        self.cmd_delay = config.getfloat('cmd_delay', 0.08)
        self.uart_timeout = config.getfloat('uart_timeout', 2.0)
        self.save_path = config.get('save_path', '/tmp')

        # register G-code commands
        self.gcmd.register_command('REVO_PZ_CMD', self.cmd_revo_pz_cmd,
                                   desc="Send arbitrary command to Revo PZ board: REVO_PZ_CMD MSG=<str>")
        self.gcmd.register_command('REVO_PZ_STATUS', self.cmd_revo_pz_status,
                                   desc="Request STATUS from Revo PZ and print parsed settings")
        self.gcmd.register_command('REVO_PZ_SET_PRESET', self.cmd_revo_pz_set_preset,
                                   desc="Set preset number: REVO_PZ_SET_PRESET PRESET=<0-7>")
        self.gcmd.register_command('REVO_PZ_SET_FULL', self.cmd_revo_pz_set_full,
                                   desc="Set full settings: REVO_PZ_SET_FULL ARGS=<A,BBB,C,D,EEE,FFF,G[,H]>")
        self.gcmd.register_command('REVO_PZ_REC_TRIG', self.cmd_revo_pz_rec_trig,
                                   desc="Run REC TRIG and optionally save data: REVO_PZ_REC_TRIG [FNAME=name]")
        self.gcmd.register_command('REVO_PZ_REPORT_ADC', self.cmd_revo_pz_report_adc,
                                   desc="Run REPORT ADC and optionally save data: REVO_PZ_REPORT_ADC [FNAME=name]")

        LOG.info("RevoPZProbe initialized on I2C addr 0x%02X", self.address)

    # ---------- low-level I2C wrapper ----------
    def _i2c_write(self, data_bytes):
        """Write raw bytes over the Klipper MCU I2C wrapper.
           data_bytes should be a bytes or bytearray.
           Modify this if your bridge expects special framing.
        """
        try:
            # Some Klipper I2C helpers accept bytes directly:
            self.i2c.i2c_write(data_bytes)
        except Exception as e:
            LOG.error("I2C write failed: %s", e)
            raise

    def _i2c_read(self, length):
        """Read raw bytes from the I2C bridge.
           Returns bytes. Modify if the bridge needs special handling.
        """
        try:
            data = self.i2c.i2c_read(length)
            return data
        except Exception as e:
            LOG.error("I2C read failed: %s", e)
            raise

    # ---------- higher level ----------
    def send_command(self, cmd_str, read_after=True, read_len=None, delay=None):
        """Send a textual command (without trailing newline) and optionally read a response.
           Returns the raw response string (str) or ''.
        """
        if read_len is None:
            read_len = self.read_len
        if delay is None:
            delay = self.cmd_delay

        # ensure command ends with space + newline (your python example did 'msg + " \\n"')
        payload = cmd_str
        # Some firmware require space before newline; mimic example: add a space then newline.
        if not payload.endswith('\n'):
            payload = payload + ' \n'
        data = bytearray(payload.encode('utf-8'))
        LOG.debug("Sending to Revo PZ: %r", payload)
        try:
            self._i2c_write(data)
        except Exception as e:
            LOG.error("Failed to send command %r: %s", cmd_str, e)
            return ''

        if not read_after:
            return ''

        # allow board to process & respond
        time.sleep(delay)
        return self._read_response(timeout=self.uart_timeout, max_len=read_len)

    def _read_response(self, timeout=2.0, max_len=1024):
        """Read until timeout; accumulate bytes and return as UTF-8 string.
           This uses repeated small reads because Klipper I2C read may return empty or partial blocks.
        """
        deadline = time.time() + timeout
        buf = bytearray()
        # Try a few reads until timeout
        while time.time() < deadline:
            try:
                chunk = self._i2c_read(max_len)
            except Exception:
                break
            if not chunk:
                # no data; small sleep then loop
                time.sleep(0.05)
                continue
            # chunk may be bytes or bytearray
            if isinstance(chunk, str):
                chunk = chunk.encode('utf-8')
            buf.extend(chunk)
            # if ASCII newline present, we may decide to stop earlier
            if b'\n' in buf:
                # allow a tiny pause for additional lines
                time.sleep(0.02)
                # try one more read to capture remaining bytes
                try:
                    extra = self._i2c_read(max_len)
                    if extra:
                        buf.extend(extra)
                except Exception:
                    pass
                break
        try:
            text = buf.decode('utf-8', errors='ignore')
        except Exception:
            text = ''.join(chr(b) for b in buf)
        # trim nulls and control chars at ends
        return text.strip('\x00\r\n ')

    # ---------- parsing helpers ----------
    def parse_status(self, status_text):
        """
        Parse a STATUS reply and return dict. Examples of STATUS reply formats vary by firmware.
        This function attempts to be robust:
        Expected pieces either CSV-like or "KEY:VAL" pairs. We'll attempt CSV first.
        """
        if not status_text:
            return {}

        text = status_text.strip()
        # If it looks like comma-separated fields (SET style) - find digits
        if ',' in text:
            parts = [p.strip() for p in text.split(',') if p.strip() != '']
            # heuristics: if first token is an integer -> assume A,BBB,C...
            try:
                parsed = {}
                # first token may be 'A' or 'SET A' or just digits
                vals = []
                for p in parts:
                    # remove any non-digit except minus or dot
                    vals.append(p)
                parsed['raw_csv'] = vals
                # try more structured decode where possible:
                if len(vals) >= 7:
                    parsed['preset'] = vals[0]
                    parsed['threshold'] = vals[1]
                    parsed['trigger_direction'] = vals[2]
                    parsed['filter_active'] = vals[3]
                    parsed['filter_center'] = vals[4]
                    parsed['filter_bandwidth'] = vals[5]
                    parsed['safety_trigger'] = vals[6]
                    if len(vals) >= 8:
                        parsed['output_polarity'] = vals[7]
                return parsed
            except Exception:
                # fallback textual
                return {'raw': text}
        else:
            # try KEY:VAL pairs or other formats
            parsed = {}
            tokens = text.replace(';', ',').split(',')
            for tok in tokens:
                if ':' in tok:
                    k, v = tok.split(':', 1)
                    parsed[k.strip()] = v.strip()
            if parsed:
                return parsed
            # final fallback
            return {'raw': text}

    # ---------- user-facing commands ----------
    def cmd_revo_pz_cmd(self, gcmd):
        msg = gcmd.get('MSG', None)
        if not msg:
            gcmd.respond_info("Usage: REVO_PZ_CMD MSG=<command string>")
            return
        resp = self.send_command(msg)
        # return multi-line output in response_info
        if resp:
            for line in resp.splitlines():
                gcmd.respond_info(line)
        else:
            gcmd.respond_info("No response")

    def cmd_revo_pz_status(self, gcmd):
        resp = self.send_command("STATUS")
        parsed = self.parse_status(resp)
        gcmd.respond_info("Raw STATUS: " + (resp or "<empty>"))
        # print parsed struct nicely
        if parsed:
            gcmd.respond_info("Parsed STATUS:")
            for k, v in parsed.items():
                gcmd.respond_info("  %s = %s" % (k, v))
        else:
            gcmd.respond_info("Could not parse STATUS")

    def cmd_revo_pz_set_preset(self, gcmd):
        preset = gcmd.get_int('PRESET', None)
        if preset is None:
            gcmd.respond_info("Usage: REVO_PZ_SET_PRESET PRESET=<0-7>")
            return
        if preset < 0 or preset > 7:
            gcmd.respond_info("PRESET out of range (0..7)")
            return
        resp = self.send_command("SET %d" % preset)
        gcmd.respond_info("Response: " + (resp or "<empty>"))
        # also print parsed settings (STATUS returned by SET X)
        parsed = self.parse_status(resp)
        if parsed:
            gcmd.respond_info("Parsed:")
            for k, v in parsed.items():
                gcmd.respond_info("  %s = %s" % (k, v))

    def cmd_revo_pz_set_full(self, gcmd):
        args = gcmd.get('ARGS', None)
        if not args:
            gcmd.respond_info("Usage: REVO_PZ_SET_FULL ARGS=<A,BBB,C,D,EEE,FFF,G[,H]>")
            return
        # ensure we send exactly as device expects: "SET A,BBB,C,D,EEE,FFF,G"
        cmd = "SET " + args.strip()
        resp = self.send_command(cmd)
        gcmd.respond_info("Response: " + (resp or "<empty>"))
        parsed = self.parse_status(resp)
        if parsed:
            gcmd.respond_info("Parsed STATUS after SET:")
            for k, v in parsed.items():
                gcmd.respond_info("  %s = %s" % (k, v))

    def _capture_stream_to_list(self, cmd, expected_count=None, timeout=5.0):
        """Run a command that prints lines of integers (REC TRIG / REPORT ADC).
           Returns list of lines (strings). If expected_count is given, will try to collect that many lines.
        """
        resp = self.send_command(cmd, read_after=True, read_len=self.read_len)
        # Some devices print many lines continuously; if the first read didn't capture all, continue reading
        all_text = resp or ''
        t0 = time.time()
        # keep attempting short reads until timeout or no more data
        while time.time() - t0 < timeout:
            extra = self._read_response(timeout=0.25, max_len=self.read_len)
            if extra:
                all_text += ("\n" + extra)
            else:
                break
        # Split to lines and clean
        lines = [l.strip() for l in all_text.splitlines() if l.strip()!='']
        return lines

    def _save_lines(self, lines, fname):
        try:
            os.makedirs(self.save_path, exist_ok=True)
            path = os.path.join(self.save_path, fname)
            with open(path, 'w') as f:
                for line in lines:
                    f.write(line + '\n')
            return path
        except Exception as e:
            LOG.error("Failed to save %s: %s", fname, e)
            return None

    def cmd_revo_pz_rec_trig(self, gcmd):
        fname = gcmd.get('FNAME', None)
        gcmd.respond_info("Starting REC TRIG (this may take a second)...")
        lines = self._capture_stream_to_list("REC TRIG", timeout=6.0)
        if not lines:
            gcmd.respond_info("No data returned from REC TRIG")
            return
        # device doc: REC TRIG records 1000 readings (100 before, 900 after) ~7.7kHz sampling
        gcmd.respond_info("Received %d lines from REC TRIG" % len(lines))
        if fname:
            path = self._save_lines(lines, fname)
            if path:
                gcmd.respond_info("Saved REC TRIG to %s" % path)
            else:
                gcmd.respond_info("Failed to save REC TRIG")
        else:
            # print first/last lines with counts
            display_count = min(10, len(lines))
            for i in range(display_count):
                gcmd.respond_info("L%03d: %s" % (i+1, lines[i]))
            if len(lines) > display_count:
                gcmd.respond_info("... (%d total lines)" % len(lines))

    def cmd_revo_pz_report_adc(self, gcmd):
        fname = gcmd.get('FNAME', None)
        gcmd.respond_info("Starting REPORT ADC (may take ~0.2s + transfer time)...")
        lines = self._capture_stream_to_list("REPORT ADC", timeout=6.0)
        if not lines:
            gcmd.respond_info("No data returned from REPORT ADC")
            return
        gcmd.respond_info("Received %d lines from REPORT ADC" % len(lines))
        if fname:
            path = self._save_lines(lines, fname)
            if path:
                gcmd.respond_info("Saved REPORT ADC to %s" % path)
            else:
                gcmd.respond_info("Failed to save REPORT ADC")
        else:
            # show a few samples
            display_count = min(10, len(lines))
            for i in range(display_count):
                gcmd.respond_info("L%03d: %s" % (i+1, lines[i]))
            if len(lines) > display_count:
                gcmd.respond_info("... (%d total lines)" % len(lines))

def load_config(config):
    return RevoPZProbe(config)
