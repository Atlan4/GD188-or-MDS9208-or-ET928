firmware v0.79 
Fixed: the key that wakes the meter from sleep no longer also runs its own function. Previously, waking the meter with AUTO, SAVE or BL (brightness) also opened the value memory, switched to AUTO range or changed the brightness. The key press that causes the wake-up is now ignored, and the meter returns to its last state as before.
Changed: default Probe reset thresholds are now 100 pF (C), 60 digits (V,A) and 800 digits (V-AC). They apply only after the settings in the EEPROM are reset.

v0.80 Fixed jump and trigger position issues in saved waveforms and during STOP mode; F4 BACK and EXIT now return to the live view; SAVE captures the live waveform even after viewing a previously saved one; ROLL mode remains active after returning from the menu; menu time values ​​no longer include leading zeros; odd-numbered time settings disabled when Gen/Scope is OFF.

v0.81 Added sizing options for selected measurements (Show: OFF/x1/x2/x3/AUTO); OPEN function now operates without relay switching; V/div and time settings can be adjusted while viewing a saved waveform.

An alternative firmware has been created for the above measuring devices.
It has only been tested on GD188 and ET928.

Units with serial numbers ranging from E3202 1001581 to E3202 1200345 should, with 99% certainty, use the same measurement chip, so they should work with the given firmware. Of course, I offer no guarantees.

Important note: I do not recommend overwriting the original uP. It is not certain that your measuring chip uses the same instructions as the GD188 that I have. Next week I plan to try the modification on ETxxx, but for that I need to order a completely new uP that I will resolder and upload the alternative firmware to.

If you want to go back, it would be a good idea to make a backup of the 24c256 eeprom on the uP, and use the new uP for experiments and keep the original one with the official firmware.

No one guarantees that incorrect commands will not damage the measuring chip.

The ORIGINAL firmware is not available!!!! Do everything at your own risk.

all uP pins have been identified. PB12 aka RM1 should trigger the calibration of the measurement chip. This has not been tested nor is it implemented in the custom firmware.

I also recommend making a backup of the eeprom for the measurement chip, it contains calibration values.
