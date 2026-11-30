# ESP32_Bluetooth_Speaker-Recorder
ESP32 Bluetooth Speaker

A custom-designed Bluetooth speaker built around the ESP32 microcontroller, featuring a hand-soldered PCB, round TFT display, dual microphones, and WAV playback.

Features
Bluetooth A2DP audio streaming
WAV file playback from microSD card
1.28" round TFT display (GC9A01) showing song title and artist
Dual I2S MEMS microphones (MS3625) for stereo recording
MAX98357A I2S amplifier driving dual 4Ω speakers in series
KY-040 rotary encoder for volume control
TTP223 capacitive touch sensor
TP5100 lithium battery charging module
Boost converter for 5V rail
Custom 2-layer PCB designed in KiCad (150mm × 100mm)
Hardware
Component	Part
Microcontroller	ESP32 WROOM Dev Board
Amplifier	MAX98357A
Display	GC9A01 1.28" Round TFT
Microphones	MS3625 I2S MEMS
Storage	MicroSD module
Battery charger	TP5100 module
Volume control	KY-040 Rotary Encoder
Touch input	TTP223


PCB
Designed in KiCad. 2-layer, 150×100mm, manufactured by JLCPCB.


Software
Built with PlatformIO (Arduino framework) on ESP32.


Libraries used:
BluetoothA2DPSink for BT audio
Arduino_GFX for display
ESP-IDF I2S driver for audio output
