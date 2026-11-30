#include <Arduino.h>
#include <Arduino_GFX_Library.h>

#include <arduinoFFT.h>

#include "BluetoothA2DPSink.h"

#include "SD.h"
#include "SPI.h"
#include "driver/i2s.h"

#include <time.h>
#include <Wifi.h>

#include "esp_wifi.h"
#include "esp_task_wdt.h"
#include <Preferences.h>
unsigned long prevNVSMillis = 0;   // Tracks last NVS time-save (every 60s)

BluetoothA2DPSink a2dp_sink;

// ─── Volume knob ─────────────────────────────────────────
#define Vol_SW 32
#define Vol_DT 34
#define Vol_CLK 19

// ─── Display config ─────────────────────────────────────────
// GC9A01 round LCD via SPI
#define SCL 18
#define SDA 23
#define RES 2
#define DC 4
#define CS 5

#define CUSTOM_BLUE gfx->color565(89,215,240)

// ─── Touch pin config ─────────────────────────────────────────
#define Touch_pin 13

// ─── Microphone config ─────────────────────────────────────────
// INMP441 MEMS microphone (I2S)
#define MIC_SCK 14
#define MIC_WS 21
#define MIC_SD 36 //VP

// ─── SD card config ─────────────────────────────────────────
// SD card on HSPI bus (separate from display SPI)
#define SD_CS 17
#define SD_MISO 22
#define SD_MOSI 16
#define SD_SCK 15

// ─── Record pin config ─────────────────────────────────────────
#define Record_pin 33

// ─── Visualiser config ─────────────────────────────────────────
#define FFT_SAMPLES    64
#define NUM_BARS       10
#define BAR_MAX_H      45
#define VIS_Y_BOTTOM  130
#define VIS_X_START    50
#define BAR_WIDTH      12
#define BAR_GAP         3



// ─── FFT ───────────────────────────────────────────────────────
double vReal[FFT_SAMPLES]; // stores real values of audio input
double vImag[FFT_SAMPLES]; // stores imaginary values of audio input (zero)
ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, FFT_SAMPLES, 44100.0); // setting up the FFT library to use the vReal and vImage as determined

// ─── Ring buffer ───────────────────────────────────────────────
#define SAMPLE_BUFFER_SIZE 256
volatile int16_t sampleBuffer[SAMPLE_BUFFER_SIZE];
volatile int sampleHead  = 0; // writer head to tell the sample where to start writing
volatile int sampleCount = 0;

// ─── Bar initialisation ───────────────────────────────────────────────
int prevBarHeights[NUM_BARS] = {0};

// ─── Functions below Loop ───────────────────────────────────────────────
void Volume_display(int vol);
void pause_play_skip_rewind();
void title_artist_scroll();
void set_dis();
void wav_dis();
void selection();
void wav_browse();
void list_browse();
void TIME();
void clock_face();
void clock_hands();

// ─── Song title initialize ───────────────────────────────────────────────
String title = "";
String longTitle = "";    // Scrolling copy of title (characters shifted left each tick)
int title_len = 0;

// ─── Artist initialize ───────────────────────────────────────────────
String artist = "";
String longArtist = "";   // Scrolling copy of artist name
int artist_len = 0;

// ─── Scroll initialize ───────────────────────────────────────────────
int scroll = 240;
unsigned long prevScroll1 = 0;   // Millis timer for title scroll
unsigned long prevScroll2 = 0;   // Millis timer for artist scroll

// ─── Vol Millis initialize ───────────────────────────────────────────────
unsigned long currentMillis = 0;
unsigned long prevMillis = 0;
bool lastclk = 0;
int clk = 0;
int dt = 0;
int volume = 50;   // Volume 0–100 (maps to A2DP 0–127 or volFactor 0–1.0)

// ─── Clock initialise ───────────────────────────────────────────────
unsigned long prevClockMillis = 0;
int hour = 0;
int minutes = 0;
int seconds= 0;
int date = 0;
int mon = 0;
int year = 0;
bool clocked = false;
// Last drawn hand endpoints — used to erase old hands before redrawing
int lastxmin= 0;
int lastymin = 0;
int lastxhr=0;
int lastyhr=0;
int lastsec=0;

// ─── Visualiser Millis initialise ───────────────────────────────────────────────
unsigned long prevVisMillis = 0;
bool titleDrawn = false;    // Prevents redrawing static title every loop iteration
bool artistDrawn = false;   // Prevents redrawing static artist every loop iteration

// ─── LCD Bus initialise ───────────────────────────────────────────────
// GC9A01 round 240x240 LCD over software SPI
Arduino_DataBus *bus = new Arduino_ESP32SPI(DC, CS, SCL, SDA, -1);
Arduino_GFX *gfx = new Arduino_GC9A01(bus,RES,0,true);

// ─── Touch Sensor initialise ───────────────────────────────────────────────
unsigned long prevTouchMillis = 0;
bool touched = false;
bool lastTouched = false;
int touch_counter = 0;   // Counts taps within 500ms window: 1=play/pause, 2=next, 3+=prev
bool played = 0;

// ───  Rotary knob sw initialise ───────────────────────────────────────────────
bool SW = false;
bool lastSW = false;

// ─── Recording or not ───────────────────────────────────────────────
bool Recording = false;
bool lastRecord = false;

// ─── SD card file handlers objects initialize ───────────────────────────────────────────────
File soundfile;
uint32_t bytecount = 0;    // Tracks bytes written during recording (for WAV header)
int fileIndex = 0;         // Auto-increments so each recording gets a unique filename

bool saved= false;
unsigned long saveMillis = 0;

// ─── SD card file handlers objects initialize 2 (wav playback) ───────────────────────────────────────────────
uint8_t buff[1024];          // Read buffer for WAV file chunks
uint8_t stereo_buff[2048];   // Doubled buffer for mono→stereo conversion

String list[100];    // File paths found on SD card
String folder[20];   // Folder paths found on SD card

int filecount = 0;
int foldercount = 0;
bool skipped = false;   // True if "System Volume Information" folder was skipped

String folderName = " ";
String fileName = " ";

TaskHandle_t wavTaskHandle = NULL;   // Handle for the FreeRTOS WAV playback task

// ─── HSPI SPI for SD card module ───────────────────────────────────────────────
// Using HSPI so SD and display don't share the same SPI bus
SPIClass sdSPI(HSPI);

// ─── Screen Modes ───────────────────────────────────────────────
enum ScreenMode{
  CLOCK,
  SETTING,
  BLUETOOTH,
  WAV,
  LISTS,
  PLAY,
};

ScreenMode currentMode = CLOCK;
int pos = 0;

bool switched = false;   // Triggers LCD redraw in updateLCD()

// ─── FreeRTOsTask global variables ───────────────────────────────────────────────
volatile bool wavPaused  = false;
volatile bool wavPlaying = false;
volatile float volFactor = 1.0;   // Volume scale factor 0.0–1.0 for WAV playback

struct WavParams {
    String filename;
};

WavParams params;

// WAV file header writer
// Writes a standard 44-byte PCM WAV header at the start of the file
// Called twice: once with datasize=0 as a placeholder, then again with the real byte count after recording stops
// ───────────────────────────────────────────────────────────────
void Wav_Header(File f, uint32_t datasize){
  uint32_t sampleRate = 44100;
  uint16_t numchannel = 1;
  uint16_t bitsPerSamp = 16;
  uint32_t byteRate = sampleRate * numchannel * bitsPerSamp / 8;
  uint16_t blockAlign = numchannel * bitsPerSamp /8;
  uint32_t chunkSize = datasize + 36;

  f.seek(0);   // Always write header at byte 0
  f.write((const uint8_t*) "RIFF",    4);
  f.write((uint8_t*)&chunkSize,       4);
  f.write((const uint8_t*)"WAVE",     4);
  f.write((const uint8_t*)"fmt ",     4);

  uint32_t subChunkSize = 16;

  f.write((uint8_t*)&subChunkSize,   4);

  uint16_t audioFormat = 1;   // PCM = 1 (uncompressed)

  f.write((uint8_t*)&audioFormat,     2);
  f.write((uint8_t*)&numchannel,      2);
  f.write((uint8_t*)&sampleRate,      4);
  f.write((uint8_t*)&byteRate,        4);
  f.write((uint8_t*)&blockAlign,      2);
  f.write((uint8_t*)&bitsPerSamp,     2);
  f.write((const uint8_t*)"data",     4);
  f.write((uint8_t*)&datasize,        4);
}

// INMP441 Mic setup config
// Configures I2S port 1 as receiver for the INMP441 MEMS microphone
// 32-bit samples (mic outputs 24-bit left-justified in 32-bit frame), stereo format
// ───────────────────────────────────────────────────────────────
void Mic_setup(){
  i2s_config_t mic_config = {
    .mode                   = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX), // receiver mode for ESP32
    .sample_rate            = 44100,
    .bits_per_sample        = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format         = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format   = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags       = 0,
    .dma_buf_count          = 4,
    .dma_buf_len            = 1024,
    .use_apll               = false,
    .tx_desc_auto_clear     = false
  };

  i2s_pin_config_t mic_pins = {
    .bck_io_num = MIC_SCK ,
    .ws_io_num = MIC_WS ,
    .data_out_num = I2S_PIN_NO_CHANGE ,
    .data_in_num = MIC_SD
  };

  i2s_driver_install (I2S_NUM_1, &mic_config, 0, NULL);
  i2s_set_pin (I2S_NUM_1, &mic_pins);
  i2s_zero_dma_buffer(I2S_NUM_1);
}

// ─── Recording ───────────────────────────────────────────────────────────────

// rec_start: initialises mic, finds a free filename (Rec0.wav, Rec1.wav...), creates the file,
// writes a placeholder header, then shows the recording screen
// ───────────────────────────────────────────────────────────────
void rec_start(){

  Mic_setup();
  String filename;

  // ─── do/while loop (run at least once) ───────────────────────────────────────────────
  do {
    filename = "/Rec" + String(fileIndex++) + ".wav"; // check if the file exists on the SD card
  } while (SD.exists(filename)); // and increment the index if exists

  soundfile = SD.open(filename, FILE_WRITE); // recordfile = file handler for all the read/write
  if (!soundfile){
    Serial.println("Failed to create file");
    return;
  }

  Wav_Header(soundfile,0); // 0 = placeholder since no audio data is recorded at the start
  bytecount = 0;
  Recording = true;
  gfx->fillScreen(BLACK);
  gfx->fillCircle(120,100,15,RED);   // Red dot recording indicator
  gfx->setCursor(15, 130);
  gfx->setTextColor(WHITE);
  gfx->setTextSize(2);
  gfx->print("Recording...");
  gfx->setCursor(15, 145);
  gfx->print(filename);

  Serial.println("Recording: " + filename);
}


// rec_process: called every loop while recording
// Reads a 256-sample I2S block (32-bit), downshifts to 16-bit, and writes to SD
// The >> 14 shift: 32-bit raw → drop bottom 14 bits → 18-bit → cast to 16-bit
// ───────────────────────────────────────────────────────────────
void rec_process(){
  int32_t rawBuff[256];
  int16_t writeBuff[128];
  size_t bytesread = 0;

  i2s_read(I2S_NUM_1, rawBuff, sizeof(rawBuff), &bytesread, 0);

  if(bytesread > 0){
    uint32_t samplesRead = bytesread / 4;   // 4 bytes per 32-bit sample
    uint32_t writeIndex = 0;

    for(uint32_t i=0; i<samplesRead; i+=2){
      writeBuff[writeIndex++] = (int16_t)((rawBuff[i] >> 14)); //right shift the bits from rawBuff by 14 and store in writeBuff

      //Serial.printf("bytesread=%d\n", bytesread);
    }

    soundfile.write((uint8_t*)writeBuff, writeIndex*2);
    bytecount += writeIndex*2;


  }
}


// rec_stop: finalises the recording
// Seeks back to byte 0 and rewrites the WAV header with the real data size,
// closes the file, then shows a 5-second "saving" screen before returning to clock
// ───────────────────────────────────────────────────────────────
void rec_stop(){
  if (!Recording) return;

  Wav_Header(soundfile , bytecount);   // Overwrite placeholder header with actual size
  soundfile.close();

  Recording = false;

  saved = true;
  saveMillis = millis();
  gfx->fillScreen(BLACK);
  gfx->setCursor(10, 110);
  gfx->setTextColor(WHITE);
  gfx->setTextSize(2);
  gfx->print("Saving...    ");
  gfx->setCursor(10, 125);
  gfx-> print("Wait for 5 seconds");
  Serial.println("Saved");



}

// recordButton: detects a falling edge on the record pin
// Pauses Bluetooth if playing, then toggles recording on/off
// ───────────────────────────────────────────────────────────────
void recordButton(){
  bool btn = digitalRead(Record_pin);


  if (!btn && lastRecord ){
    delay(50);
    if (a2dp_sink.get_audio_state()==2){   // 2 = playing
       a2dp_sink.pause();
       played = false;
    }


    if (Recording) rec_stop();
    else rec_start();

  }
  lastRecord = btn;
}



// AUDIO STREAM CALLBACK
// Called by the A2DP library whenever a new Bluetooth audio chunk arrives
// Forwards audio to I2S (so it plays through the amp) and also feeds the visualiser ring buffer
// ───────────────────────────────────────────────────────────────
void audio_data_callback(const uint8_t *data, uint32_t length) {
  // Forward audio to I2S so sound still plays
  size_t bytesWritten = 0;
  i2s_write(I2S_NUM_0, data, length, &bytesWritten, 0); // pdMS gives buffer time to drain old data without blocking Bluetooth

  // Also fill ring buffer for visualiser
  int16_t *samples    = (int16_t *)data;
  uint32_t numSamples = length / 2; // each sample contains 16 bits thus 2 bytes
  for (uint32_t i = 0; i < numSamples; i += 2) {
    sampleBuffer[sampleHead] = samples[i];
    sampleHead = (sampleHead + 1) % SAMPLE_BUFFER_SIZE; // modulo = 0 (wrapped) when sampleHead=256
    if (sampleCount < SAMPLE_BUFFER_SIZE) sampleCount++;
  }
}

// DRAW VISUALISER
// ───────────────────────────────────────────────────────────────
void draw_visualiser() {
  if (sampleCount < FFT_SAMPLES) return;

  for (int i = 0; i < FFT_SAMPLES; i++) {
    // idx is the actual position of the samples inside sampleBuffer
    //since sampleHead can point anywhere on the buffer, i cannot be used; limits from 0 to 63
    // sampleHead points to the next empty slot thus the real 64 samples are positioned before the sampleHead
    // sampleHead - FFT_SAMPLES + i translates the i to idx e.g., if sampleHead = 100, idx = 100 - 64 + 0 = 36 (the oldest sample)
    // if i = 63, idx = 99 (the most recent)
    // + SAMPLE_BUFFER_SIZE is the ensure the calculation is positive and % SAMPLE_BUFFER_SIZE wrap to 0 when idx=256
    int idx  = (sampleHead - FFT_SAMPLES + i + SAMPLE_BUFFER_SIZE) % SAMPLE_BUFFER_SIZE;
    // reduce the sample values from -32767 to +32767 to -1 to +1
    vReal[i] = sampleBuffer[idx] / 32768.0;
    vImag[i] = 0.0;
  }
  // removes sharp discontinuities at each block of audio samples by tapering the edge nearly to zero (e.g., 0.8)
  // discontinuites causes fake artificial high frequency between each chunk of data, errors known as 'spectral leakage'
  FFT.windowing(FFT_WIN_TYP_HAMMING, FFT_FORWARD); // FFT_FORWARD ensures data goes from time domain to frequency domain
  FFT.compute(FFT_FORWARD); // convert the amplitude audio data from vReal and vImag to frequency
  // thus vReal and vImag now has frequency values
  FFT.complexToMagnitude(); // calculates the magnitude of vReal and vImage by pythagoras ( sqrt(real^2 + imag^2))
  //overwrites the magnitudes (loudness) into vReal

  int binsPerBar = (FFT_SAMPLES / 2) / NUM_BARS;
  // divides by 2 since half is the mirror of the another half in FFT and by NUM_BARS to have equal bins per bar

  for (int bar = 0; bar < NUM_BARS; bar++) {// loops through num of bars
    double mag = 0;
    for (int b = 0; b < binsPerBar; b++) {
      mag += vReal[1 + bar * binsPerBar + b]; // based on binsPerBar, the loudness values from vReal is summed
      //e.g.,the first bar can have 3 different values of loudness summed if the binsPerBar = 3
      // vReal[0] represent DC components thus start from 1
      // since the num of bars < total freq bins in vReal (half of FFT samples), they have to be grouped and averaged
    }
    mag /= binsPerBar; // averages out the loudness in vReal

    int barH = (int)(mag * BAR_MAX_H * 5); //scaled the height of bar into visible height with BAR_MAX_H and scaler(5)
    barH = constrain(barH, 0, BAR_MAX_H);

    int x     = VIS_X_START + bar * (BAR_WIDTH + BAR_GAP);
    int prevH = prevBarHeights[bar];

    if (prevH > 0) // only when the prev height of the bar is greater than zero will be changed to new height
      gfx->fillRect(x, VIS_Y_BOTTOM - prevH, BAR_WIDTH, prevH, BLACK);

    uint16_t colour;
    if      (barH > BAR_MAX_H * 0.75) colour = RED;
    else if (barH > BAR_MAX_H * 0.40) colour = YELLOW;
    else                               colour = GREEN;

    if (barH > 0)
      gfx->fillRect(x, VIS_Y_BOTTOM - barH, BAR_WIDTH, barH, colour);

    prevBarHeights[bar] = barH;
  }
}

// clear_song_start: A2DP audio state callback
// Clears the song/artist text area and resets strings when a new track starts streaming
// ───────────────────────────────────────────────────────────────
void clear_song_start(esp_a2d_audio_state_t state, void *ptr){
  if (state==ESP_A2D_AUDIO_STATE_STARTED){
    i2s_zero_dma_buffer(I2S_NUM_0);   // Flush any stale audio from the I2S buffer
     gfx->fillRect(0, 138, 240, 50, BLACK);
    title = "";
    artist = "";
    longTitle = "";
    longArtist = "";


  }
}

// read_song_artist: AVRC metadata callback
// Called by the A2DP library when track metadata arrives over Bluetooth
// id 0x1 = song title, id 0x2 = artist name
// ───────────────────────────────────────────────────────────────
void read_song_artist(uint8_t id ,const uint8_t *text){
  if (id == 0x1 ){
    gfx->fillRect(0, 135, 240, 45, BLACK);
    title= " ";
    longTitle = " ";
    title = (char*)text;
    longTitle = title;
    title_len = title.length() * 12;   // Approximate pixel width (font is ~12px per char at size 2)
    Serial.printf("Song: %s\n",text);
    titleDrawn = false;

  };

  if (id == 0x2){
    gfx->fillRect(0, 150, 240, 15, BLACK); // Clear old artist area
    artist = " ";
    longArtist = " ";
    artist = (char*)text;
    longArtist = artist;
    artist_len = artist.length() * 12;
    Serial.printf("Artist: %s\n",text);
    artistDrawn = false;
  };

}

// setup_i2s_amp: configures I2S port 0 for audio output to MAX98357 amp
// Called by the WAV playback task with the sample rate and bit depth read from the WAV header
// ───────────────────────────────────────────────────────────────
void setup_i2s_amp(uint32_t sampleRate, i2s_bits_per_sample_t i2s_bits) {


  i2s_config_t config = {
    .mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate          = sampleRate,
    .bits_per_sample      = i2s_bits,
    .channel_format       = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags     = 0,
    .dma_buf_count        = 8,
    .dma_buf_len          = 64,
    .use_apll             = true,    // Use audio PLL for lower jitter
    .tx_desc_auto_clear   = true
  };
  i2s_driver_install(I2S_NUM_0, &config, 0, NULL);

  i2s_pin_config_t pin_config = {
    .bck_io_num   = 27,   // Bit clock
    .ws_io_num    = 25,   // Word select (L/R clock)
    .data_out_num = 26,   // Data to amp
    .data_in_num  = I2S_PIN_NO_CHANGE
  };
  i2s_set_pin(I2S_NUM_0, &pin_config);
}

// start_bluetooth: initialises A2DP sink with I2S output config and registers callbacks
// Sets up: audio forwarding, song metadata, state change handling
// Also draws the playback control icons (play, skip, rewind)
// ───────────────────────────────────────────────────────────────
void start_bluetooth(){



  i2s_config_t config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = 44100,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = 0,
    .dma_buf_count = 16,
    .dma_buf_len = 512,
    .use_apll = true,
    .tx_desc_auto_clear = true
  };
  a2dp_sink.set_i2s_config(config);

  i2s_pin_config_t pin_config={
    .bck_io_num = 27,
    .ws_io_num = 25,
    .data_out_num = 26,
    .data_in_num = I2S_PIN_NO_CHANGE
  };

  a2dp_sink.set_pin_config(pin_config);

  a2dp_sink.set_stream_reader(audio_data_callback, true);    // Register raw audio callback (feeds visualiser)

  a2dp_sink.set_on_audio_state_changed(clear_song_start);    // Clear display when new track starts

  a2dp_sink.set_avrc_metadata_callback(read_song_artist);    // Get song/artist metadata over AVRC


  a2dp_sink.start ("Speaker_K");   // Bluetooth device name
  i2s_zero_dma_buffer(I2S_NUM_0);

  a2dp_sink.set_volume(50);

  // Draw playback control icons (skip forward, skip back, play)
  gfx->fillTriangle(140, 190, 140, 196, 145, 193, WHITE);
  gfx->fillRect(145, 190, 2, 7, WHITE);

  gfx->fillTriangle(100, 190, 100, 196, 95, 193, WHITE);
  gfx->fillRect(93, 190, 2, 7, WHITE);

  gfx->fillTriangle(115, 192, 115, 202, 125, 197, WHITE);


}

// wav_callback: FreeRTOS task that plays a WAV file from SD card
// Runs on core 0 so it doesn't block the main loop on core 1
// Reads WAV header to get format info, then streams audio chunks to I2S
// Handles mono→stereo conversion and applies volume scaling
// ───────────────────────────────────────────────────────────────
void wav_callback(void* parameter){

  WavParams* p =(WavParams*)parameter;
  String filename = p->filename;


  size_t soundBytes = 0 ;
  size_t bytesWritten = 0;

  uint16_t numChannels;
  uint32_t sampleRate;
  uint16_t bitsPerSample;
  i2s_bits_per_sample_t i2s_bits;

  soundfile = SD.open(filename,FILE_READ);

  if (!soundfile){
    Serial.println("Failed to open file");
    vTaskDelete(NULL);
    return;
  }

  // Read format fields from WAV header at known byte offsets
  soundfile.seek(22);
  soundfile.read((uint8_t*)&numChannels,2);

  soundfile.seek(24);
  soundfile.read((uint8_t*)&sampleRate,4);

  soundfile.seek(34);
  soundfile.read((uint8_t*)&bitsPerSample,2);

  Serial.printf("channels=%d sampleRate=%d bits=%d\n", numChannels, sampleRate, bitsPerSample);

  if (bitsPerSample==16){
    i2s_bits=I2S_BITS_PER_SAMPLE_16BIT;
  }
  else if (bitsPerSample==32){
    i2s_bits=I2S_BITS_PER_SAMPLE_32BIT;
  }
  if (bitsPerSample==24){
    i2s_bits=I2S_BITS_PER_SAMPLE_24BIT;
  }



  setup_i2s_amp(sampleRate,i2s_bits);

  soundfile.seek(44);   // Skip past 44-byte WAV header to reach raw audio data

  while(soundfile.available()!=0){
    if (wavPaused){delay(10); continue;}   // Spin while paused
    if (!wavPlaying){break;}               // Exit if stopped
    soundBytes = soundfile.read(buff,sizeof(buff));

    if (numChannels<=1){
      // Mono file: duplicate each sample to both L and R channels for stereo output
      int16_t* mono = (int16_t*) buff; //casting
      int16_t* stereo = (int16_t*) stereo_buff;
      uint32_t monosamples = soundBytes/2;

      for (int i=0; i<monosamples; i++){
        int32_t scaled = (int32_t)(mono[i] * volFactor);
        int16_t clamped = (int16_t)constrain(scaled,-32768, 32767);
        stereo[i*2] = clamped;      // Left channel
        stereo[i*2+1] = clamped;    // Right channel (copy)
      }
      i2s_write(I2S_NUM_0, stereo_buff, soundBytes*2, &bytesWritten, pdMS_TO_TICKS(5));
    }

    else{
      // Stereo file: apply volume scaling in-place, then write directly
      int16_t* samples = (int16_t*)buff; //casting buff as 16bits to control volume
      for (int i = 0; i < soundBytes/2; i++) {
        int32_t scaled = (int32_t)(samples[i] * volFactor);
        samples[i]= (int16_t)constrain(scaled,-32768, 32767);
      }
      i2s_write(I2S_NUM_0, buff, soundBytes, &bytesWritten, pdMS_TO_TICKS(5));
    }

  }

  soundfile.close();
  wavPlaying=false;
  vTaskDelete(NULL);   // Task cleans itself up when done
}

// filesBrowse: scans an SD card directory and fills the list[] and folder[] arrays
// Skips "System Volume Information" (Windows metadata folder)
// ───────────────────────────────────────────────────────────────
void filesBrowse(String path){
  File direct = SD.open(path);

  while(true){
    File files = direct.openNextFile();

    if (!files){break;}

    String name = files.name();
    if (name == "System Volume Information") { files.close(); skipped = true; continue; }

    if (files.isDirectory()){

      folder[foldercount] = "/"+ String(files.name());
      foldercount++;

    }
    else{
      list[filecount] = "/"+ String(files.name());
      filecount++;
    }
    files.close();
  }
  direct.close();
}


// ScreenSwitch: handles encoder button presses for menu navigation
// Detects falling edge on Vol_SW (button pressed) and transitions between screen modes
// ───────────────────────────────────────────────────────────────
void ScreenSwitch(){
  SW = digitalRead(Vol_SW);

  if (SW==LOW && lastSW==HIGH){

    if (currentMode==CLOCK){
      currentMode = SETTING;

    }
    else if (currentMode==SETTING){
      if (pos==-1){currentMode=CLOCK; pos=0;}

      else if (pos==0){currentMode=BLUETOOTH;}

      else if (pos==1){currentMode=WAV; filesBrowse("/"); pos=0;}   // Scan SD root when entering WAV mode

    }
    else if (currentMode==BLUETOOTH){
      a2dp_sink.end();   // Properly stop A2DP before leaving Bluetooth mode
      delay(500);
      currentMode= CLOCK;
    }
    else if (currentMode==WAV){
      if (pos==-1){
        currentMode = SETTING;
        skipped=false;
        pos=0;
      }
      else if (foldercount==0){currentMode=PLAY; fileName=list[pos];}                          // No folders — go straight to file
      else {currentMode=LISTS; folderName = folder[pos];  filesBrowse(folderName); pos=0;}    // Enter selected folder
    }
    else if (currentMode==LISTS){
      if (pos==-1){
        currentMode = WAV;
        pos=0;
      }
      else{currentMode=PLAY;fileName=list[pos];}

    }
    else if (currentMode==PLAY){
      currentMode = LISTS;
       wavPaused=true;   // Pause playback when navigating back
    }

    switched = true;
  }
    lastSW = SW;
}

// Encoder: reads the rotary encoder and updates pos or volume
// 5ms debounce on CLK to avoid jitter
// In BLUETOOTH/PLAY: adjusts volume; in menus: scrolls selection
// ───────────────────────────────────────────────────────────────
void Encoder(){

  if (currentMillis - prevMillis > 5){
    clk = digitalRead (Vol_CLK);
    dt = digitalRead (Vol_DT);
    prevMillis = currentMillis;
    if (clk != lastclk){
      if (currentMode==BLUETOOTH||currentMode==PLAY){

          if (clk != dt){volume+=2;}
          else {volume-=2;}

          volume = constrain(volume, 0, 100);

          if (currentMode==BLUETOOTH){
          a2dp_sink.set_volume(volume+2);}   // A2DP volume is 0–127; +2 gives slight headroom

          else{volFactor = volume/100.0;}    // WAV uses a float scale factor instead

          Serial.println(volume);
          Volume_display(volume);

      }
      else if (currentMode==SETTING){

        if (clk != dt){pos--;}
        else {pos++;}

        pos = constrain(pos,-1,1);   // -1=Back, 0=Bluetooth, 1=WAV

        switched=true;

      }

      else if (currentMode == WAV){
        if (clk != dt){pos--;}
        else {pos++;}

        // Scroll through folders if any exist, otherwise scroll through files
        if (foldercount>0){pos = constrain(pos,-1,foldercount);}
        else if (foldercount==0){pos = constrain(pos,-1,filecount);}

        switched=true;

      }
      else if (currentMode==LISTS){
        if (clk != dt){pos--;}
        else {pos++;}

        pos = constrain(pos,-1,filecount);

        switched = true;
      }
      lastclk = clk;
    }
  }
}

// updateLCD: redraws the display only when switched==true
// Clears screen and calls the appropriate draw function for the current mode
// ───────────────────────────────────────────────────────────────
void updateLCD(){
  if (switched==true){

    gfx-> fillScreen(BLACK);
    if(currentMode==CLOCK){
        TIME();
        clock_face();
        clock_hands();
    }
    else if(currentMode==SETTING){
      set_dis();
    }
    else if(currentMode==BLUETOOTH){
      start_bluetooth();
    }
    else if(currentMode==WAV){
      if (foldercount>0){wav_browse();}
      else{list_browse();}
    }
    else if(currentMode==LISTS){
      list_browse();
    }
    else if (currentMode==PLAY){
      wav_dis();
    }
    switched=false;
  }
}

void setup() {

  Serial.begin(115200);

  // Check Record_pin at boot — if held LOW, enter WiFi time-sync mode
  // This syncs time from NTP and saves it to NVS (flash), then reboots into normal mode
  pinMode(Record_pin, INPUT_PULLUP);
delay(100);

if (digitalRead(Record_pin) == LOW){
  Serial.println("WiFi sync mode...");

  if (!gfx->begin()) { Serial.println("LCD Failed"); }
  gfx->fillScreen(BLACK);
  gfx->setCursor(20, 110);
  gfx->setTextColor(WHITE);
  gfx->setTextSize(2);
  gfx->print("Syncing time...");

  WiFi.begin("VM2DB2E8-EXT", "bpktc6fTrvVc");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("WiFi connected");

  // Sync time from NTP with UK timezone (GMT/BST auto-switching)
  configTime(0, 0, "pool.ntp.org");
  setenv("TZ", "GMT0BST,M3.5.0/1,M10.5.0", 1);   // POSIX tz string: BST starts last Sun March, ends last Sun October
  tzset();

  struct tm timeInfo;
  while (!getLocalTime(&timeInfo)) delay(500);
  Serial.println("Time synced");

  // Save Unix timestamp to NVS so it survives power cycles
  Preferences prefs;
  prefs.begin("clock", false);
  prefs.putLong("time", time(NULL));
  prefs.end();

  gfx->fillScreen(BLACK);
  gfx->setCursor(20, 110);
  gfx->setTextColor(GREEN);
  gfx->print("Time synced!");
  gfx->setCursor(20, 130);
  gfx->setTextColor(WHITE);
  gfx->setTextSize(1);
  gfx->printf("%02d:%02d:%02d", timeInfo.tm_hour, timeInfo.tm_min, timeInfo.tm_sec);
  delay(2000);

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(500);
  ESP.restart();   // Reboot into normal mode
}

// Normal boot: restore time from NVS (or fall back to compile-time timestamp)
Preferences prefs;
prefs.begin("clock", false);
time_t savedTime = prefs.getLong("time", BUILD_TIMESTAMP);
prefs.end();

struct timeval tv;
tv.tv_sec = savedTime;
tv.tv_usec = 0;
settimeofday(&tv, NULL);   // Set ESP32 internal clock
setenv("TZ", "GMT0BST,M3.5.0/1,M10.5.0", 1);
tzset();
Serial.println("Time restored from NVS");

  pinMode(SD_MISO, INPUT_PULLUP);
  pinMode(Vol_CLK, INPUT_PULLUP);
  pinMode(Vol_DT, INPUT_PULLUP);
  pinMode(Vol_SW, INPUT_PULLUP);
  delay(500);
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI);

  if (!gfx->begin()) {
      Serial.println("LCD Setup Failed!");
  }

  gfx->fillScreen(BLACK);

  pinMode(Record_pin, INPUT_PULLUP);

  if(!SD.begin(SD_CS,sdSPI)){
    Serial.println("SD card mount failed!");
  }
  else{
    Serial.println("SD card mounted");
  }

  gfx->fillScreen(BLACK);


}

// ─── MAIN LOOP ───────────────────────────────────────────────────────────────
void loop() {

  currentMillis = millis();

  recordButton();

  // While recording: only process mic audio, skip everything else
  if (Recording) {rec_process();
  return;}

  // While saving: wait 5 seconds then return to clock
  if (saved) {
    //Serial.printf("saved=true elapsed=%lu\n", currentMillis - saveMillis);
    if (millis() - saveMillis > 5000) {
      saved = false;
      gfx->fillScreen(BLACK);
      currentMode = CLOCK;
      switched=true;
    }

    return;
  }


ScreenSwitch();
Encoder();

// Save current time to NVS every 60 seconds (keeps clock accurate across reboots)
if (currentMillis - prevNVSMillis > 60000){
  prevNVSMillis = currentMillis;
  Preferences prefs;
  prefs.begin("clock", false);
  prefs.putLong("time", time(NULL));
  prefs.end();
}

if (currentMode==BLUETOOTH){
  // Update visualiser every 60ms (~16fps)
  if (currentMillis - prevVisMillis > 60) {
    prevVisMillis = currentMillis;
    draw_visualiser();
  }

  title_artist_scroll();

  pause_play_skip_rewind();

}
else if (currentMode==PLAY){
pause_play_skip_rewind();
}


// Update analogue clock face every second
if (currentMode == CLOCK && currentMillis-prevClockMillis>1000) {

  prevClockMillis = currentMillis;
  TIME();
  clock_face();
  clock_hands();
}

updateLCD();



}

// TIME: reads current local time from ESP32's internal clock (set via NTP or NVS)
// ───────────────────────────────────────────────────────────────
void TIME(){



    struct tm timeInfo;
    getLocalTime(&timeInfo);

    hour= timeInfo.tm_hour;
    minutes= timeInfo.tm_min;
    seconds= timeInfo.tm_sec;

    date = timeInfo.tm_mday;
    mon = timeInfo.tm_mon + 1;      // tm_mon is 0-indexed
    year = timeInfo.tm_year + 1900; // tm_year is years since 1900


}

// clock_face: draws the clock circle, 12 tick marks, and updates the seconds display
// Quarter-hour ticks (0, 3, 6, 9) are drawn shorter to distinguish them
// Erases old seconds text before writing new value
// ───────────────────────────────────────────────────────────────
void clock_face(){
   gfx->drawCircle(120, 120, 110, WHITE);

   for (int i=0; i<12 ; i++){
      float angle = i*PI/6;
      int length = 100;
      if (i%3==0){
        length = 90;   // Shorter tick at quarter-hours
      }
      int x1 = (cos(angle)*110)+120;
      int y1= 120-(sin(angle)*110);
      int x2= (cos(angle)*length)+120;
      int y2 = 120-(sin(angle)*length);



      gfx->drawLine(x1,y1,x2,y2,WHITE);
   }

  // Erase old seconds value then draw new one
  gfx->setCursor(175,60);
  gfx->setTextColor(BLACK);
  gfx->setTextSize(1);
  gfx->print(lastsec);

  gfx->setCursor(175,60);
  gfx->setTextColor(WHITE);
  gfx->setTextSize(1);

  gfx->print(seconds);
  lastsec= seconds;
}

// clock_hands: draws hour and minute hands on the analogue clock face
// Erases last hand positions (stored in lastx/y vars) then draws new ones
// Minute hand: 85px, hour hand: 65px
// Angles computed in radians; -PI/2 offsets so 12 o'clock is at the top
// ───────────────────────────────────────────────────────────────
void clock_hands(){

  // Erase previous hands
  gfx->drawLine(120,120,lastxmin,lastymin,BLACK);
  gfx->drawLine(120,120,lastxhr,lastyhr,BLACK);

  float ang_min= (minutes * PI/30)-PI/2;
  if(hour>12){hour-=12;}   // Convert 24h to 12h for the hand position
  float ang_hr = (hour* PI/6+ minutes* PI/360)-PI/2;   // Hour hand moves gradually between hours

  int xmin = (cos(ang_min)*85)+120;
  int ymin = (sin(ang_min)*85)+120;

  int xhr = (cos(ang_hr)*65)+120;
  int yhr= (sin(ang_hr)*65+120);

  lastxmin = xmin;
  lastymin = ymin;

  lastxhr = xhr;
  lastyhr = yhr;


  gfx->drawLine(120,120,xmin,ymin,WHITE);
  gfx->drawLine(120,120,xhr,yhr,WHITE);
  Serial.println(hour);
  Serial.println(minutes);
  Serial.println(ang_hr);
  Serial.println(ang_min);

}

// Volume_display: draws a volume bar and numeric value on screen
// Erases the old bar area first, then draws a grey background bar and a green fill
// ───────────────────────────────────────────────────────────────
void Volume_display(int vol){

  gfx->fillRect(40, 210, 200, 10, BLACK);   // Clear previous display

  gfx->setCursor(165,210);
  gfx->setTextColor(WHITE);
  gfx->setTextSize(1);

  gfx->print(vol);



  gfx->fillRect(60, 210, 100, 5, LIGHTGREY);   // Background track
  gfx->fillRect(60, 210, vol, 5, GREEN);        // Fill proportional to volume (0–100px)


}

// pause_play_skip_rewind: handles touch gestures for playback control
// Counts taps within a 500ms window:
//   1 tap  → play/pause
//   2 taps → next track (Bluetooth) or N/A (WAV)
//   3+ taps → previous track (Bluetooth)
// Touch icon is updated to show current play/pause state
// ───────────────────────────────────────────────────────────────
void pause_play_skip_rewind(){

  touched = digitalRead(Touch_pin);

    if (touched == HIGH && lastTouched == LOW){
      touch_counter++;
      prevTouchMillis = currentMillis;
      touch_counter= constrain(touch_counter,0,5);

    }

  // After 500ms of no new taps, process the accumulated count
  if (currentMillis - prevTouchMillis > 500){

    if (currentMode==BLUETOOTH){

      if (touch_counter == 1){
        if (a2dp_sink.get_audio_state() != 2 || !played ){
          a2dp_sink.play();
          Serial.println ("Played");
          played = true;
          // Replace pause icon with play triangle
          gfx->fillRect(115, 182, 10, 20, BLACK);
          gfx->fillTriangle(115, 192, 115, 202, 125, 197, WHITE);

        }
        else{
          a2dp_sink.pause();
          Serial.println ("Paused");
          played = false;
          // Replace play triangle with pause bars
          gfx->fillTriangle(115, 192, 115, 202, 125, 197, BLACK);
          gfx->fillRect(115, 182, 4, 20, WHITE);
          gfx->fillRect(121, 182, 4, 20, WHITE);
        }

      }
      else if (touch_counter == 2){
        // Mute briefly to avoid a pop when skipping
        a2dp_sink.set_volume(0);
        delay(50);
        a2dp_sink.next();
        i2s_zero_dma_buffer(I2S_NUM_0);
        delay(200);
        a2dp_sink.set_volume(volume);
      }
      else if (touch_counter >= 3){
        a2dp_sink.set_volume(0);
        delay(50);
        a2dp_sink.previous();
        i2s_zero_dma_buffer(I2S_NUM_0);
        delay(200);
        a2dp_sink.set_volume(volume);
      }
    }

    else if (currentMode==PLAY && touch_counter>=1){
    // Any tap in WAV mode toggles pause
    if(!wavPaused){
      wavPaused=true;
      gfx->fillTriangle(115, 192, 115, 202, 125, 197, BLACK);
      gfx->fillRect(115, 182, 4, 20, WHITE);
      gfx->fillRect(121, 182, 4, 20, WHITE);
    }

    else{
      wavPaused=false;
      gfx->fillRect(115, 182, 10, 20, BLACK);
      gfx->fillTriangle(115, 192, 115, 202, 125, 197, WHITE);
    }
  }
    touch_counter = 0;

  }


  lastTouched = touched;
}

// set_dis: draws the settings menu (Bluetooth, WAV, Back)
// ───────────────────────────────────────────────────────────────
void set_dis(){

  gfx->setTextColor(CUSTOM_BLUE);
  gfx->setTextSize(2);

  gfx->setCursor(135,25);
  gfx->print("Back");

  gfx->setCursor(65,110);
  gfx->print("Bluetooth");

  gfx->setCursor(65,130);
  gfx->print("WAV");

  selection();
}

// title_artist_scroll: handles song title and artist display on the Bluetooth screen
// If text fits on screen (< 240px wide) it's drawn once and left static
// If text is too long, it scrolls by shifting one character left every 150ms
// ───────────────────────────────────────────────────────────────
void title_artist_scroll(){

    if (title_len < 240){
    if (!titleDrawn){
    gfx->setCursor(20, 140);
    gfx->setTextColor(YELLOW);
    gfx->setTextSize(2);
    gfx->print(title);
    titleDrawn=true;}
  }

  else {
    if(currentMillis - prevScroll1 > 150) {
      prevScroll1 = currentMillis;

      gfx->fillRect(0, 140, 240, 30, BLACK);
      gfx->setCursor(20, 140);
      gfx->setTextColor(YELLOW);
      gfx->setTextSize(2);
      gfx->print(longTitle.substring(0, 16));   // Show first 16 chars of shifted string

      longTitle = longTitle.substring(1) + "     "+title;   // Rotate: drop first char, append title with gap

    }
  }
  if (artist_len < 240){
    if (!artistDrawn){
    gfx->setCursor(30, 160);
    gfx->setTextColor(LIGHTGREY);
    gfx->setTextSize(2);
    gfx->print(artist);
    artistDrawn=true;}
  }
  else{
    if(currentMillis - prevScroll2 > 150) {
      prevScroll2 = currentMillis;

      gfx->fillRect(0, 160, 240, 30, BLACK);
      gfx->setCursor(30, 160);
      gfx->setTextColor(LIGHTGREY);
      gfx->setTextSize(2);
      gfx->print(longArtist.substring(0, 16));

      longArtist = longArtist.substring(1) + "     "+artist;
    }
  }
}

// list_browse: draws the file list from the current folder (3 items at a time)
// Groups of 3 scroll with pos so the selected item is always visible
// ───────────────────────────────────────────────────────────────
void list_browse(){
  gfx->setTextColor(CUSTOM_BLUE);
  gfx->setTextSize(2);

  gfx->setCursor(45,25);
  if (skipped){gfx->print("WAV");}       // If only Windows metadata folder was found, show root label
  else{gfx->print(folderName);}

  if (pos%3==0){

    gfx->setCursor(65,110);
    gfx->print(list[pos]);

    gfx->setCursor(65,130);
    gfx->print(list[pos+1]);

    gfx->setCursor(65,150);
    gfx->print(list[pos+2]);
  }
  else if ((pos-1)%3==0){

    gfx->setCursor(65,110);
    gfx->print(list[pos-1]);

    gfx->setCursor(65,130);
    gfx->print(list[pos]);

    gfx->setCursor(65,150);
    gfx->print(list[pos+1]);
  }

  else if ((pos-2)%3==0){
    gfx->setCursor(65,110);
    gfx->print(list[pos-2]);

    gfx->setCursor(65,130);
    gfx->print(list[pos-1]);

    gfx->setCursor(65,150);
    gfx->print(list[pos]);
  }
  gfx->setCursor(135,25);
  gfx->print("Back");

  selection();
}

// wav_browse: same as list_browse but shows folders instead of files
// ───────────────────────────────────────────────────────────────
void wav_browse(){
  gfx->setTextColor(CUSTOM_BLUE);
  gfx->setTextSize(2);

  gfx->setCursor(45,25);
  gfx->print("WAV");

  if (pos%3==0){

    gfx->setCursor(65,110);
    gfx->print(folder[pos]);

    gfx->setCursor(65,130);
    gfx->print(folder[pos+1]);

    gfx->setCursor(65,150);
    gfx->print(folder[pos+2]);
  }
  else if ((pos-1)%3==0){

    gfx->setCursor(65,110);
    gfx->print(folder[pos-1]);

    gfx->setCursor(65,130);
    gfx->print(folder[pos]);

    gfx->setCursor(65,150);
    gfx->print(folder[pos+1]);
  }

  else if ((pos-2)%3==0){
    gfx->setCursor(65,110);
    gfx->print(folder[pos-2]);

    gfx->setCursor(65,130);
    gfx->print(folder[pos-1]);

    gfx->setCursor(65,150);
    gfx->print(folder[pos]);
  }
  gfx->setCursor(135,25);
  gfx->print("Back");

  selection();
}

// wav_dis: sets up and starts WAV playback
// Stops any active Bluetooth/WAV task first, displays the filename,
// then launches wav_callback as a FreeRTOS task on core 0
// ───────────────────────────────────────────────────────────────
void wav_dis(){

  a2dp_sink.end();   // Stop Bluetooth before using I2S for WAV
  delay(500);

  if (wavTaskHandle != NULL){
    wavPlaying = false;
    wavPaused = false;
    delay(300);
    wavTaskHandle = NULL;
  }


  params.filename = fileName;
  String file = fileName;



  gfx->setCursor(10, 110);
  gfx->setTextColor(LIGHTGREY);
  gfx->setTextSize(2);
  gfx->print(file);
  gfx->setCursor(12, 125);
  gfx->print("playing...");

  // Draw play icon
  gfx->fillTriangle(115, 192, 115, 202, 125, 197, WHITE);

  // Draw skip/rewind icons
  gfx->fillTriangle(140, 190, 140, 196, 145, 193, WHITE);
  gfx->fillRect(145, 190, 2, 7, WHITE);

  gfx->fillTriangle(100, 190, 100, 196, 95, 193, WHITE);
  gfx->fillRect(93, 190, 2, 7, WHITE);


  wavPlaying=true;

  // Launch playback on core 0 (loop() runs on core 1 by default on ESP32)
  xTaskCreatePinnedToCore(
    wav_callback, // task function
    "wav_callback",    // task name
    8192,          // stack size
    &params,       // parameter (pointer to struct)
    1,             // priority
    &wavTaskHandle,          // task handle
    0              // core 0
  );




}

// selection: draws a triangle indicator next to the currently selected menu item
// pos==-1 → Back (top right), pos%3==0 → first item, etc.
// ───────────────────────────────────────────────────────────────
void selection(){
  if (pos==-1){
    gfx->fillTriangle(120, 37, 120, 27, 125, 32, WHITE);   // Back indicator
    gfx->fillTriangle(45, 142, 45, 132, 50, 137, BLACK);
    gfx->fillTriangle(45, 122, 45, 112, 50, 117, BLACK);
    gfx->fillTriangle(45, 162, 45, 152, 50, 157, BLACK);
  }
  else if (pos%3==0){
    gfx->fillTriangle(120, 37, 120, 27, 125, 32, BLACK);
    gfx->fillTriangle(45, 122, 45, 112, 50, 117, WHITE);   // First item indicator
    gfx->fillTriangle(45, 142, 45, 132, 50, 137, BLACK);
    gfx->fillTriangle(45, 162, 45, 152, 50, 157, BLACK);
  }
  else if ((pos-1)%3==0){
    gfx->fillTriangle(120, 37, 120, 27, 125, 32, BLACK);
    gfx->fillTriangle(45, 122, 45, 112, 50, 117, BLACK);
    gfx->fillTriangle(45, 142, 45, 132, 50, 137, WHITE);   // Second item indicator
    gfx->fillTriangle(45, 162, 45, 152, 50, 157, BLACK);
  }
  else if ((pos-2)%3==0){
    gfx->fillTriangle(120, 37, 120, 27, 125, 32, BLACK);
    gfx->fillTriangle(45, 122, 45, 112, 50, 117, BLACK);
    gfx->fillTriangle(45, 142, 45, 132, 50, 137, BLACK);
    gfx->fillTriangle(45, 162, 45, 152, 50, 157, WHITE);   // Third item indicator
  }
}
