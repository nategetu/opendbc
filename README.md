Evidence for zoompilot/opendbc#30: the second i-stop of route `9a9359ba4e1f9bea/00000018--5cbf2a994f`, 65 s across segments 11 and 12.

`istop_stop2_trimmed.zst` opens with openpilot's `LogReader`. It is trimmed for privacy: no GPS, map, video or device data, no VIN
(the `carParams` field is blank and CAN 0x40A, which broadcasts it, is removed), and only CAN addresses listed in `mazda_2017.dbc`.
The three `mazdaIStopRestart` log messages are cut down to their event fields.
