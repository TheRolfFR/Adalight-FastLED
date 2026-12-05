#include "FastLED.h"

// --- General Settings
const uint16_t 
	Num_Leds   =  178;         // strip length
const uint8_t
	Brightness =  255;        // maximum brightness

#define LED_TYPE    WS2812B  // led strip type for FastLED
#define COLOR_ORDER GRB      // colororder of the stripe, set RGB in hyperion
#define PIN_DATA    8        // led data output pin

// --- Serial Settings
const unsigned long
	SerialSpeed    = 115200;  // serial port speed
const uint16_t
	SerialTimeout  = 60;      // time before LEDs are shut off if no data (in seconds), 0 to disable

// --- Optional Settings (uncomment to add)
#define SERIAL_FLUSH          // Serial buffer cleared on LED latch
#define CLEAR_ON_START     // LEDs are cleared on reset

// --- Optional FastLED Settings (uncomment to add)
#define DITHER_MODE BINARY_DITHER  // BINARY_DITHER or DISABLE_DITHER
#define POWER_LIMIT 5, 8000 // Power limit (Voltage, milliAmps)

// --------------------------------------------------------------------

#include <FastLED.h>


CRGB leds[Num_Leds];

// A 'magic word' (along with LED count & checksum) precedes each block
// of LED data; this assists the microcontroller in syncing up with the
// host-side software and properly issuing the latch (host I/O is
// likely buffered, making usleep() unreliable for latch). You may see
// an initial glitchy frame or two until the two come into alignment.
// The magic word can be whatever sequence you like, but each character
// should be unique, and frequent pixel values like 0 and 255 are
// avoided -- fewer false positives. The host software will need to
// generate a compatible header: immediately following the magic word
// are three bytes: a 16-bit count of the number of LEDs (high byte
// first) followed by a simple checksum value (high byte XOR low byte
// XOR 0x55). LED data follows, 3 bytes per LED, in order R, G, B,
// where 0 = off and 255 = max brightness.

const uint8_t magic[] = {
	'A','d','a'};
#define MAGICSIZE  sizeof(magic)

// Check values are header byte # - 1, as they are indexed from 0
#define HICHECK    (MAGICSIZE)
#define LOCHECK    (MAGICSIZE + 1)
#define CHECKSUM   (MAGICSIZE + 2)

enum processModes_t {Header, Data} mode = Header;

uint32_t ledIndex;           // current index in the LED array
uint32_t ledsRemaining;      // count of LEDs still to write, set by checksum (u16 + 1)

unsigned long lastByteTime;  // ms timestamp, last byte received
unsigned long lastAckTime;   // ms timestamp, lask acknowledge to the host

unsigned long (*const now)(void) = millis;  // timing function
const unsigned long Timebase     = 1000;    // time units per second

void headerMode(uint8_t c);
void dataMode(uint8_t c);
void groupProcessing();
void timeouts();

// Macros initialized
#ifdef SERIAL_FLUSH
	#undef SERIAL_FLUSH
	#define SERIAL_FLUSH while(Serial.available() > 0) { Serial.read(); }
#else
	#define SERIAL_FLUSH
#endif

#ifdef POWER_LIMIT
  #define POWER_MAXPOWER FastLED.setMaxPowerInVoltsAndMilliamps(POWER_LIMIT);
#else
  #define POWER_MAXPOWER
#endif

void setup(){
	#if defined(PIN_DATA)
    FastLED.addLeds<LED_TYPE, PIN_DATA, COLOR_ORDER>(leds, Num_Leds);
	#else
		#error "No LED output pins defined. Check your settings at the top."
	#endif
	
	FastLED.setBrightness(Brightness);

	#ifdef CLEAR_ON_START
		FastLED.show();
	#endif
	Serial.begin(SerialSpeed);
	Serial.print("Ada\n"); // Send ACK string to host

	lastByteTime = lastAckTime = millis(); // Set initial counters
}

void loop(){ 
	const int c = Serial.read();  // read one byte

	// if there is data available
	if(c >= 0){
		lastByteTime = lastAckTime = now(); // Reset timeout counters

		switch(mode) {
			case Header:
				headerMode(c);
				break;
			case Data:
				dataMode(c);
				break;
		}
	}
	else {
		// No new data
		timeouts();
	}
}

void headerMode(uint8_t c){
	static uint8_t
		headPos,
		hi, lo, chk;

	if(headPos < MAGICSIZE){
		// Check if magic word matches
		if(c == magic[headPos]) {headPos++;}
		else {headPos = 0;}
	}
	else{
		// Magic word matches! Now verify checksum
		switch(headPos){
			case HICHECK:
				hi = c;
				headPos++;
				break;
			case LOCHECK:
				lo = c;
				headPos++;
				break;
			case CHECKSUM:
				chk = c;
				if(chk == (hi ^ lo ^ 0x55)) {
					// Checksum looks valid. Get 16-bit LED count, add 1
					// (# of LEDs is always > 0), save and reset data
					ledIndex = 0;
					ledsRemaining = (256UL * (uint32_t)hi + (uint32_t)lo + 1UL);
					fill_solid(leds, Num_Leds, CRGB::Black);
					mode = Data; // Proceed to latch wait mode
				}
				headPos = 0; // Reset header position regardless of checksum result
				break;
		}
	}
}

void dataMode(uint8_t c){
	static uint8_t channelIndex = 0;

	// if LED data is not full, save the byte
	if (ledIndex < Num_Leds) {
		leds[ledIndex].raw[channelIndex] = c;
	}
	channelIndex++;  // increment regardless, for oversized data

	// if we've filled this LED, move to the next
	if (channelIndex >= 3) {
		// reset the channel index so we can get ready to write
		// the next LED, starting on the first channel (R/G/B)
		channelIndex = 0;

		// allow this to max out at Num_Leds, so that it represents which
		// LEDs have data in them when the strip is ready to write
		if (ledIndex < Num_Leds) ledIndex++;

		// finished writing one LED, decrement the counter
		ledsRemaining--;
	}

	// if all data has been read, write the output
	if (ledsRemaining == 0) {
		#if defined(GROUPING)
		groupProcessing();
		#endif

		FastLED.show();
		channelIndex = 0;  // reset channel tracking
		mode = Header;     // begin next header search

		SERIAL_FLUSH;
	}
}

void timeouts(){
	const unsigned long t = now();

	// No data received. If this persists, send an ACK packet
	// to host once every second to alert it to our presence.
	if((t - lastAckTime) >= Timebase) {
		Serial.print("Ada\n"); // Send ACK string to host
		lastAckTime = t; // Reset counter

		// If no data received for an extended time, turn off all LEDs.
		if(SerialTimeout != 0 && (t - lastByteTime) >= (uint32_t) SerialTimeout * Timebase) {
			fill_solid(leds, Num_Leds, CRGB::Black);
			FastLED.show();
			mode = Header;
			lastByteTime = t; // Reset counter
		}
	}
}
