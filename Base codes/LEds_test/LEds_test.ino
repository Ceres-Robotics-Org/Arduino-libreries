#include <FastLED.h>

#define LED_PIN     2
#define NUM_LEDS    90  // Cambia esto al número de LEDs de tu tira
#define BRIGHTNESS  1
#define LED_TYPE    WS2812
//#define COLOR_ORDER RBG
#define COLOR_ORDER RGB

CRGB leds[NUM_LEDS];

void setup() {
  FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHTNESS);
}

void loop() {
  // Encender en rojo
  /*
  fill_solid(leds, NUM_LEDS, CRGB::Red);
  FastLED.show();
  delay(1000);*/

  // Cambiar a verde
  //fill_solid(leds, NUM_LEDS, CRGB::Green);
  
  fill_solid(leds, NUM_LEDS, 0x8000FF);
  FastLED.show();
  delay(1000);
  /*
  // Cambiar a azul
  fill_solid(leds, NUM_LEDS, CRGB::Blue);
  FastLED.show();
  delay(1000);*/
/*
  // Apagar
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  FastLED.show();
  delay(1000); */
}
