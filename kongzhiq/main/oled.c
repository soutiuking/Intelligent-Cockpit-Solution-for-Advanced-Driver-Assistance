/*
 * SSD1306 128x32 软件 I2C 驱动。
 * 接口与主方向盘端一致：SCL=GPIO20，SDA=GPIO21，I2C 地址字节为 0x78（7 位地址 0x3C）。
 * 显示缓存使用 128 列、4 页；上层可以整屏刷新或只刷新指定页。
 */

#include "oled.h"
#include "oledfont.h"

#define OLED_ADDR  0x78
#define OLED_CMD   0
#define OLED_DATA  1


uint8_t OLED_GRAM[128][4];


static void OLED_Delay_us(uint32_t us)
{
    for(uint32_t i = 0; i < us * 10; i++) {
        __asm__ volatile("nop");
    }
}


void OLED_SDA_Set(void)
{
    gpio_set_level(OLED_SDA_PIN, 1);
}


void OLED_SDA_Clr(void)
{
    gpio_set_level(OLED_SDA_PIN, 0);
}


void OLED_SCL_Set(void)
{
    gpio_set_level(OLED_SCL_PIN, 1);
}


void OLED_SCL_Clr(void)
{
    gpio_set_level(OLED_SCL_PIN, 0);
}


void OLED_Init(void)
{
    gpio_config_t io_conf = {};

    /* 主方向盘端的 OLED 没有独立 RES 引脚，只配置软件 I2C 的两根线。 */
    io_conf.pin_bit_mask = (1ULL << OLED_SCL_PIN) | (1ULL << OLED_SDA_PIN);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io_conf);

    /* OLED 模块自带硬件复位，直接发送 SSD1306 初始化序列。 */
    OLED_WR_Byte(0xAE, OLED_CMD);
    OLED_WR_Byte(0xD5, OLED_CMD);
    OLED_WR_Byte(0x80, OLED_CMD);
    OLED_WR_Byte(0xA8, OLED_CMD);
    OLED_WR_Byte(0x1F, OLED_CMD);  /* 1/32 duty (128x32) */
    OLED_WR_Byte(0xD3, OLED_CMD);
    OLED_WR_Byte(0x00, OLED_CMD);
    OLED_WR_Byte(0x40, OLED_CMD);
    OLED_WR_Byte(0x8D, OLED_CMD);
    OLED_WR_Byte(0x14, OLED_CMD);
    OLED_WR_Byte(0x20, OLED_CMD);
    OLED_WR_Byte(0x02, OLED_CMD);
    OLED_WR_Byte(0xA1, OLED_CMD);
    OLED_WR_Byte(0xC8, OLED_CMD);
    OLED_WR_Byte(0xDA, OLED_CMD);
    OLED_WR_Byte(0x02, OLED_CMD);  /* 128x32: sequential COM */
    OLED_WR_Byte(0x81, OLED_CMD);
    OLED_WR_Byte(0xCF, OLED_CMD);
    OLED_WR_Byte(0xD9, OLED_CMD);
    OLED_WR_Byte(0xF1, OLED_CMD);
    OLED_WR_Byte(0xDB, OLED_CMD);
    OLED_WR_Byte(0x30, OLED_CMD);
    OLED_WR_Byte(0xA4, OLED_CMD);
    OLED_WR_Byte(0xA6, OLED_CMD);
    OLED_WR_Byte(0xAF, OLED_CMD);

    OLED_Clear();
}


void I2C_Start(void)
{
    OLED_SDA_Set();
    OLED_SCL_Set();
    OLED_Delay_us(4);
    OLED_SDA_Clr();
    OLED_Delay_us(4);
    OLED_SCL_Clr();
}


void I2C_Stop(void)
{
    OLED_SDA_Clr();
    OLED_SCL_Set();
    OLED_Delay_us(4);
    OLED_SDA_Set();
    OLED_Delay_us(4);
}


void I2C_WaitAck(void)
{
    OLED_SDA_Set();
    OLED_Delay_us(2);
    OLED_SCL_Set();
    OLED_Delay_us(2);
    OLED_SCL_Clr();
    OLED_Delay_us(2);
}


void Send_Byte(uint8_t dat)
{
    uint8_t i;
    for(i = 0; i < 8; i++) {
        OLED_SCL_Clr();
        OLED_Delay_us(2);
        if(dat & 0x80) {
            OLED_SDA_Set();
        } else {
            OLED_SDA_Clr();
        }
        dat <<= 1;
        OLED_SCL_Set();
        OLED_Delay_us(2);
    }
    OLED_SCL_Clr();
}


void OLED_WR_Byte(uint8_t dat, uint8_t mode)
{
    I2C_Start();
    Send_Byte(OLED_ADDR);
    I2C_WaitAck();
    if(mode) {
        Send_Byte(0x40);
    } else {
        Send_Byte(0x00);
    }
    I2C_WaitAck();
    Send_Byte(dat);
    I2C_WaitAck();
    I2C_Stop();
}


void OLED_Refresh(void)
{
    uint8_t i, n;
    for(i = 0; i < 4; i++) {
        OLED_WR_Byte(0xB0 + i, OLED_CMD);
        OLED_WR_Byte(0x00, OLED_CMD);
        OLED_WR_Byte(0x10, OLED_CMD);
        I2C_Start();
        Send_Byte(OLED_ADDR);
        I2C_WaitAck();
        Send_Byte(0x40);
        I2C_WaitAck();
        for(n = 0; n < 128; n++) {
            Send_Byte(OLED_GRAM[n][i]);
            I2C_WaitAck();
        }
        I2C_Stop();
    }
}

/* 只刷新指定页，页号范围为 0~3；用于降低频繁状态更新时的 I2C 占用。 */
void OLED_RefreshPages(uint8_t start, uint8_t end)
{
    if (start > 3U) start = 0U;
    if (end > 3U) end = 3U;
    for (uint8_t page = start; page <= end; ++page) {
        OLED_WR_Byte((uint8_t)(0xB0U + page), OLED_CMD);
        OLED_WR_Byte(0x00U, OLED_CMD);
        OLED_WR_Byte(0x10U, OLED_CMD);
        I2C_Start();
        Send_Byte(OLED_ADDR);
        I2C_WaitAck();
        Send_Byte(0x40U);
        I2C_WaitAck();
        for (uint8_t column = 0; column < 128U; ++column) {
            Send_Byte(OLED_GRAM[column][page]);
            I2C_WaitAck();
        }
        I2C_Stop();
    }
}


void OLED_Clear(void)
{
    uint8_t i, n;
    for(i = 0; i < 4; i++) {
        for(n = 0; n < 128; n++) {
            OLED_GRAM[n][i] = 0;
        }
    }
    OLED_Refresh();
}


void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t)
{
    uint8_t i, m, n;
    if (x >= 128 || y >= 32) return;
    i = y / 8;
    m = y % 8;
    n = 1 << m;
    if(t) {
        OLED_GRAM[x][i] |= n;
    } else {
        OLED_GRAM[x][i] &= ~n;
    }
}


void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size1, uint8_t mode)
{
    uint8_t i, m, temp, size2, chr1;
    uint8_t x0 = x, y0 = y;


    if(size1 == 8) size2 = 6;
    else size2 = (size1 / 8 + ((size1 % 8) ? 1 : 0)) * (size1 / 2);


    chr1 = chr - ' ';


    for(i = 0; i < size2; i++) {
        if(size1 == 8) {
            temp = asc2_0806[chr1][i];
        } else if(size1 == 12) {
            temp = asc2_1206[chr1][i];
        } else if(size1 == 16) {
            temp = asc2_1608[chr1][i];
        } else if(size1 == 24) {
            temp = asc2_2412[chr1][i];
        } else return;

        for(m = 0; m < 8; m++) {
            if(temp & 0x01) {
                OLED_DrawPoint(x, y, mode);
            } else {
                OLED_DrawPoint(x, y, !mode);
            }
            temp >>= 1;
            y++;
        }
        x++;
        if((size1 != 8) && ((x - x0) == size1 / 2)) {
            x = x0;
            y0 = y0 + 8;
        }
        y = y0;
    }
}


void OLED_ShowString(uint8_t x, uint8_t y, const char *chr, uint8_t size1, uint8_t mode)
{
    uint8_t char_width = (size1 == 8) ? 6 : (size1 / 2);
    while((*chr >= ' ') && (*chr <= '~')) {
        if (x + char_width > 128) break;
        OLED_ShowChar(x, y, *chr, size1, mode);
        x += char_width;
        chr++;
    }
}


uint32_t OLED_Pow(uint8_t m, uint8_t n)
{
    uint32_t result = 1;
    while(n--) {
        result *= m;
    }
    return result;
}


void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size1, uint8_t mode)
{
    uint8_t t, i;
    uint8_t enshow = 0;

    for(i = 0; i < len; i++) {
        t = (num / OLED_Pow(10, len - i - 1)) % 10;
        if(enshow == 0 && i < (len - 1)) {
            if(t == 0) {
                OLED_ShowChar(x + (size1 / 2) * i, y, ' ', size1, mode);
                continue;
            } else {
                enshow = 1;
            }
        }
        OLED_ShowChar(x + (size1 / 2) * i, y, t + '0', size1, mode);
    }
}


void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t len, uint8_t size1, uint8_t mode)
{
    uint32_t temp;


    if(num < 0) {
        OLED_ShowChar(x, y, '-', size1, mode);
        num = -num;
        x += (size1 / 2);
        len--;
    }


    temp = (uint32_t)num;
    OLED_ShowNum(x, y, temp, len, size1, mode);

    x += (size1 / 2) * len;


    num -= temp;
    temp = (uint32_t)(num * 100);

    OLED_ShowChar(x, y, '.', size1, mode);
    x += (size1 / 2);
    OLED_ShowNum(x, y, temp, 2, size1, mode);
}


void OLED_ColorTurn(uint8_t i)
{
    if(i == 0) {
        OLED_WR_Byte(0xA6, OLED_CMD);
    }
    if(i == 1) {
        OLED_WR_Byte(0xA7, OLED_CMD);
    }
}


void OLED_DisplayTurn(uint8_t i)
{
    if(i == 0) {
        OLED_WR_Byte(0xC8, OLED_CMD);
        OLED_WR_Byte(0xA1, OLED_CMD);
    }
    if(i == 1) {
        OLED_WR_Byte(0xC0, OLED_CMD);
        OLED_WR_Byte(0xA0, OLED_CMD);
    }
}
