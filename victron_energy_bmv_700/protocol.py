"""Incremental VE.Direct text frame decoder."""


class FrameParser:
    """Decode checksummed text blocks, excluding interleaved HEX messages."""

    MAX_FRAME = 2048
    MAX_HEX = 1024

    def __init__(self):
        self.reset()

    def reset(self):
        self.frame = bytearray()
        self.hex_message = False
        self.hex_length = 0
        self.synced = False
        self.previous = None

    def feed(self, data):
        blocks = []
        for byte in data:
            # The checksum byte is arbitrary, including ':' and newline.
            checksum_byte = self.frame.endswith(b'\r\nChecksum\t')
            if self.hex_message:
                self.hex_length += 1
                if byte == 10:
                    self.hex_message = False
                elif self.hex_length > self.MAX_HEX:
                    self.reset()
                continue
            if byte == 58 and not checksum_byte:
                self.hex_message = True
                self.hex_length = 0
                continue
            if not self.synced:
                if self.previous == 13 and byte == 10:
                    self.synced = True
                    self.frame = bytearray(b'\r\n')
                self.previous = byte
                continue
            self.frame.append(byte)
            if checksum_byte:
                raw = bytes(self.frame)
                if sum(raw) % 256 == 0:
                    fields = self._fields(raw[:-1])
                    if fields is not None:
                        blocks.append(fields)
                # Next block starts with its own CRLF.
                self.frame.clear()
                self.synced = False
                self.previous = None
            elif len(self.frame) > self.MAX_FRAME:
                self.reset()
        return blocks

    @staticmethod
    def _fields(data):
        fields = {}
        try:
            records = data.split(b'\r\n')[1:]
            if len(records) > 23 or records[-1] != b'Checksum\t':
                return None
            for record in records[:-1]:
                name, value = record.split(b'\t', 1)
                if not name or len(name) > 32 or len(value) > 128:
                    return None
                fields[name.decode('ascii')] = value.decode('ascii')
        except (ValueError, UnicodeDecodeError):
            return None
        return fields
