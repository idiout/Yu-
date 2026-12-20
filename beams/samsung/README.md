# Samsung TV beams

Copy the `.irk` files to `sdmc:/3ds/irbeam/` on your SD card. They then show up under **Saved beams** in IR Beam.

Protocol: Samsung32. 4.5 ms mark and 4.5 ms space header, then address (0x07, sent twice), command and inverted command, least significant bit first. A bit is a 560 us mark followed by a 560 us space for 0, or a 1690 us space for 1. Carrier is about 38 kHz. The app sends a 36 kHz carrier, so range will be reduced.

| Button | Command | Common hex form |
|---|---|---|
| Power | 0x02 | 0xE0E040BF |
| Source | 0x01 | 0xE0E0807F |
| Vol Up | 0x07 | 0xE0E0E01F |
| Vol Down | 0x0B | 0xE0E0D02F |
| Mute | 0x0F | 0xE0E0F00F |
| Ch Up | 0x12 | 0xE0E048B7 |
| Ch Down | 0x10 | 0xE0E008F7 |
| Menu | 0x1A | 0xE0E058A7 |
| Info | 0x1F | 0xE0E0F807 |
| Up | 0x60 | 0xE0E006F9 |
| Down | 0x61 | 0xE0E08679 |
| Left | 0x65 | 0xE0E0A659 |
| Right | 0x62 | 0xE0E046B9 |
| Enter | 0x68 | 0xE0E016E9 |
| Return | 0x58 | 0xE0E01AE5 |
| Exit | 0x2D | 0xE0E0B44B |
| Key 0 | 0x11 | 0xE0E08877 |
| Key 1 | 0x04 | 0xE0E020DF |
| Key 2 | 0x05 | 0xE0E0A05F |
| Key 3 | 0x06 | 0xE0E0609F |
| Key 4 | 0x08 | 0xE0E010EF |
| Key 5 | 0x09 | 0xE0E0906F |
| Key 6 | 0x0A | 0xE0E050AF |
| Key 7 | 0x0C | 0xE0E030CF |
| Key 8 | 0x0D | 0xE0E0B04F |
| Key 9 | 0x0E | 0xE0E0708F |

Power, Source, Vol Up and keys 1 to 5 were checked against a published remote table (AA59-00581A). The rest are from memory of widely used Samsung code lists. Some models use a different address or discrete power on/off codes, so if a button does nothing try its neighbours or the TV's own remote model.
