#include "zf_common_headfile.h"
#include "vision_ips_fast.h"

#if defined(__TASKING__)
/* Gray-to-RGB565 preview conversion is safe to optimize independently. */
#pragma optimize acefgiklmnoprsuvwy
#pragma tradeoff 0
#endif

#define VISION_IPS_INPUT_SCALE  ((MT9V03X_W > 320U) ? 2U : 1U)
#define VISION_IPS_FRAME_W      (MT9V03X_W / VISION_IPS_INPUT_SCALE)
#define VISION_IPS_FRAME_H      (MT9V03X_H / VISION_IPS_INPUT_SCALE)
#define VISION_IPS_PIXEL_COUNT  (VISION_IPS_FRAME_W * VISION_IPS_FRAME_H)

#if defined(__TASKING__)
#pragma section all "cpu1_dsram"
#endif
IFX_ALIGN(4) static uint16 s_gray_rgb565_lut[256];
IFX_ALIGN(4) static uint16 s_rgb565_frame[VISION_IPS_PIXEL_COUNT];
IFX_ALIGN(4) static uint16 s_fill_line[320];
#if defined(__TASKING__)
#pragma section all restore
#endif

static void vision_ips_write_command(uint8 command)
{
    gpio_low(IPS200_DC_PIN_SPI);
    spi_write_8bit(IPS200_SPI, command);
    gpio_high(IPS200_DC_PIN_SPI);
}

static void vision_ips_set_region(uint16 x1, uint16 y1, uint16 x2, uint16 y2)
{
    vision_ips_write_command(0x2AU);
    spi_write_16bit(IPS200_SPI, x1);
    spi_write_16bit(IPS200_SPI, x2);

    vision_ips_write_command(0x2BU);
    spi_write_16bit(IPS200_SPI, y1);
    spi_write_16bit(IPS200_SPI, y2);

    vision_ips_write_command(0x2CU);
}

void vision_ips_fast_init(void)
{
    uint16 gray;
    uint16 pixel;

    for(gray = 0U; gray < 256U; ++gray)
    {
        s_gray_rgb565_lut[gray] = (uint16)(((gray & 0xF8U) << 8U)
                                          | ((gray & 0xFCU) << 3U)
                                          |  (gray >> 3U));
    }
    for(pixel = 0U; pixel < 320U; ++pixel)
    {
        s_fill_line[pixel] = RGB565_WHITE;
    }
}

static void vision_ips_draw_bbox(int16_t x, int16_t y, int16_t width, int16_t height, uint16 color)
{
    int16_t x0 = x;
    int16_t y0 = y;
    int16_t x1 = (int16_t)(x + width - 1);
    int16_t y1 = (int16_t)(y + height - 1);
    int16_t pixel;

    if ((width <= 1) || (height <= 1))
    {
        return;
    }
    if (x0 < 0) { x0 = 0; }
    if (y0 < 0) { y0 = 0; }
    if (x1 >= (int16_t)VISION_IPS_FRAME_W) { x1 = (int16_t)VISION_IPS_FRAME_W - 1; }
    if (y1 >= (int16_t)VISION_IPS_FRAME_H) { y1 = (int16_t)VISION_IPS_FRAME_H - 1; }
    if ((x0 >= x1) || (y0 >= y1))
    {
        return;
    }

    for (pixel = x0; pixel <= x1; ++pixel)
    {
        s_rgb565_frame[(uint32)y0 * VISION_IPS_FRAME_W + (uint16)pixel] = color;
        s_rgb565_frame[(uint32)y1 * VISION_IPS_FRAME_W + (uint16)pixel] = color;
    }
    for (pixel = y0; pixel <= y1; ++pixel)
    {
        s_rgb565_frame[(uint32)pixel * VISION_IPS_FRAME_W + (uint16)x0] = color;
        s_rgb565_frame[(uint32)pixel * VISION_IPS_FRAME_W + (uint16)x1] = color;
    }
}

static void vision_ips_draw_line(vision_tag_point_t start,
                                 vision_tag_point_t end,
                                 uint16 color)
{
    int16_t x = start.x;
    int16_t y = start.y;
    int16_t dx = (int16_t)((end.x >= start.x) ? (end.x - start.x) : (start.x - end.x));
    int16_t sx = (start.x < end.x) ? 1 : -1;
    int16_t dy = (int16_t)(-((end.y >= start.y) ? (end.y - start.y) : (start.y - end.y)));
    int16_t sy = (start.y < end.y) ? 1 : -1;
    int16_t error = (int16_t)(dx + dy);

    while (1)
    {
        if ((x >= 0) && (x < (int16_t)VISION_IPS_FRAME_W)
            && (y >= 0) && (y < (int16_t)VISION_IPS_FRAME_H))
        {
            s_rgb565_frame[(uint32)y * VISION_IPS_FRAME_W + (uint16)x] = color;
        }
        if ((x == end.x) && (y == end.y))
        {
            break;
        }
        {
            int16_t doubled = (int16_t)(2 * error);
            if (doubled >= dy) { error = (int16_t)(error + dy); x = (int16_t)(x + sx); }
            if (doubled <= dx) { error = (int16_t)(error + dx); y = (int16_t)(y + sy); }
        }
    }
}

void vision_ips_fast_show_gray(const uint8_t *image,
                               const vision_tag_result_t *result)
{
    uint16 x;
    uint16 row;

    if(NULL == image)
    {
        return;
    }

    /* Downsample only for the optional preview; recognition still receives the full frame. */
    for(row = 0U; row < VISION_IPS_FRAME_H; ++row)
    {
        const uint8 *source = image
                + (uint32)(row * VISION_IPS_INPUT_SCALE) * MT9V03X_W;
        for(x = 0U; x < VISION_IPS_FRAME_W; ++x)
        {
            s_rgb565_frame[(uint32)row * VISION_IPS_FRAME_W + x]
                    = s_gray_rgb565_lut[source[x * VISION_IPS_INPUT_SCALE]];
        }
    }

    if ((result != NULL) && (result->valid != 0U))
    {
        uint16 color = (result->predicted != 0U) ? RGB565_YELLOW : RGB565_GREEN;
        if ((result->detected != 0U) && (result->has_corners != 0U))
        {
            uint8 corner;
            for (corner = 0U; corner < 4U; ++corner)
            {
                vision_tag_point_t start = result->corners[corner];
                vision_tag_point_t end = result->corners[(corner + 1U) & 3U];
                start.x = (int16_t)(start.x / VISION_IPS_INPUT_SCALE);
                start.y = (int16_t)(start.y / VISION_IPS_INPUT_SCALE);
                end.x = (int16_t)(end.x / VISION_IPS_INPUT_SCALE);
                end.y = (int16_t)(end.y / VISION_IPS_INPUT_SCALE);
                vision_ips_draw_line(start, end, color);
            }
        }
        else
        {
            vision_ips_draw_bbox((int16_t)(result->bbox.x / VISION_IPS_INPUT_SCALE),
                                 (int16_t)(result->bbox.y / VISION_IPS_INPUT_SCALE),
                                 (int16_t)(result->bbox.width / VISION_IPS_INPUT_SCALE),
                                 (int16_t)(result->bbox.height / VISION_IPS_INPUT_SCALE), color);
        }
    }

    gpio_low(IPS200_CS_PIN_SPI);
    vision_ips_set_region(0U, 0U, VISION_IPS_FRAME_W - 1U, VISION_IPS_FRAME_H - 1U);
    /*
     * Keep each QSPI transaction to one scan line.  A single 22560-pixel
     * stream is faster on paper, but the long uninterrupted transfer can
     * produce lower-frame black blocks on the single-row-header IPS200.
     * This mirrors the proven SeekFree driver while keeping LUT conversion.
     */
    for(row = 0U; row < VISION_IPS_FRAME_H; ++row)
    {
        spi_write_16bit_array(IPS200_SPI,
                              &s_rgb565_frame[(uint32)row * VISION_IPS_FRAME_W],
                              VISION_IPS_FRAME_W);
    }
    gpio_high(IPS200_CS_PIN_SPI);
}

void vision_ips_fast_fill_region(uint16_t x,
                                 uint16_t y,
                                 uint16_t width,
                                 uint16_t height,
                                 uint16_t color)
{
    uint16 row;
    uint16 pixel;

    if((width == 0U) || (height == 0U)
            || (x >= ips200_width_max) || (y >= ips200_height_max))
    {
        return;
    }
    if((uint32)x + width > ips200_width_max)
    {
        width = (uint16)(ips200_width_max - x);
    }
    if((uint32)y + height > ips200_height_max)
    {
        height = (uint16)(ips200_height_max - y);
    }
    if(width > 320U)
    {
        width = 320U;
    }

    for(pixel = 0U; pixel < width; ++pixel)
    {
        s_fill_line[pixel] = color;
    }

    gpio_low(IPS200_CS_PIN_SPI);
    vision_ips_set_region(x, y, (uint16)(x + width - 1U), (uint16)(y + height - 1U));
    for(row = 0U; row < height; ++row)
    {
        spi_write_16bit_array(IPS200_SPI, s_fill_line, width);
    }
    gpio_high(IPS200_CS_PIN_SPI);
}
