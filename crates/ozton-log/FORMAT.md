# OZLOG v6

A recording begins with the seven bytes `4f 5a 4c 4f 47 06 fb`. Live streams
may carry the same frames without the file header. OZLOG v5 uses different
file and frame identifiers.

Each independent frame contains:

| Bytes | Meaning |
| --- | --- |
| `d3 fc` | Frame sync |
| 2 | Unsigned little-endian payload length, 4 to 8192 |
| Payload length | The record below |
| 2 | Little-endian CRC-16/CCITT-FALSE over the length and payload |

A record contains an unsigned variable-length **stream ID**, a **timestamp
flag** byte (0 or 1), an unsigned variable-length **timestamp in microseconds**
when the flag is 1, a **kind label**, and zero or more **fields** to the end
of the payload. Each field contains a label followed by one of the tagged
values below. A label is a byte length (1 through 255) followed by UTF-8 bytes.
Where application fields repeat, query consumers use the last value.

| Tag | Value bytes |
| --- | --- |
| 0, 1 | Boolean false, true. No additional bytes. |
| 2 | Unsigned variable-length integer |
| 3 | Zigzag signed integer encoded as an unsigned variable-length integer |
| 4, 5 | Little-endian IEEE 754 binary32, binary64 |
| 6, 7 | Unsigned variable-length byte count, then UTF-8 or raw bytes |

Unsigned integers use canonical unsigned LEB128, capped at 64 bits. Zigzag
maps 0 to 0, −1 to 1, 1 to 2, and so on. A numeric value can use binary32
whenever converting it back to binary64 preserves its bits, including the
sign of zero. A frame needs no prior dictionary, sample, or schema declaration.
Compression and transport framing are outside OZLOG.

Kind and field names belong to the producer and its consumers. For example,
an untimed `STREAM_SOURCE` carries `category`, and `ROBOT_POSE` carries
`method`, `x_m`, `y_m`, and `heading_rad` with optional uncertainty. A stream
ID is local to its recording. When combining inputs, a writer can change the
stream ID and checksum while copying the rest of the record verbatim.
