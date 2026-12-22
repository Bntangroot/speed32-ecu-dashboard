#include <SPI.h>
#include "graphics.h"

Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_RST);

void setupDisplay() {

    tft.begin(16000000);
    tft.setRotation(1);

#if TFT_FIX_COLOR_ORDER_RGB

    uint8_t madctl = 0x20;
    tft.sendCommand(ILI9341_MADCTL, &madctl, 1);
#endif

#if TFT_FIX_INVERT_DISPLAY
    tft.invertDisplay(true);
#else
    tft.invertDisplay(false);
#endif

    tft.fillScreen(COL_BG);
}
