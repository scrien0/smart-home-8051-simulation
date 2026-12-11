/* 智能家居监控系统：Keil4 / C51 单文件紧凑版
 * 智能制造学院24机器人1班钱星龙
 * AT89C52，11.0592MHz，12T；中文注释使用GBK。
 * 不使用浮点和printf。全部应用模块都在本main.c内。
 */
#include <REG52.H>
#include <intrins.h>
typedef unsigned char u8;
typedef unsigned int u16;
typedef signed int s16;

/* 01 引脚与可修改参数：保持原Proteus引脚 */
sbit LCD_CE=P0^0; sbit LCD_DC=P0^1; sbit LCD_CLK=P0^2;
sbit LCD_DIN=P0^3; sbit LCD_RST=P0^4;
sbit ADC_START=P1^0; sbit ADC_EOC=P1^1; sbit ADC_OE=P1^2;
sbit ADC_CLK=P1^3; sbit ADC_ALE=P1^4;
sbit ADC_A=P1^5; sbit ADC_B=P1^6; sbit ADC_C=P1^7;
sbit I2C_SDA=P0^5; sbit I2C_SCL=P0^6; sbit PIR_IN=P3^5;
sbit KEY_IN=P3^2; sbit BUZZER=P3^6; sbit ALARM_LED=P3^7;
#define TEMP_ON 400
#define TEMP_OFF 370
#define GAS_ON 60
#define GAS_OFF 55
#define SMOKE_ON 60
#define SMOKE_OFF 55
#define ADC_TIMEOUT_MS 20
#define SAMPLE_MS 200
/* ALM位：1温度，2煤气，4烟雾，8入侵，16采集故障 */
u8 gas, smoke, valid, flags, intrusion;
s16 temperature;
static volatile u8 tick;
static volatile bit sounding;
static bit adc_ok;

/* 02 时基、连续ADC时钟与无源蜂鸣器方波 */
void AdcClock_ISR(void) interrupt 1 { ADC_CLK=!ADC_CLK; }
void Timer2_ISR(void) interrupt 5 using 1
{
    static bit half;
    TF2=0;
    if(sounding) BUZZER=!BUZZER; else BUZZER=0;
    half=!half;
    if(!half) ++tick;
}
void DelayMs(u8 ms)
{
    u8 start=tick;
    while((u8)(tick-start)<ms) {}
}
void System_Init(void)
{
    EA=0; P1=0x02; P2=0xff; KEY_IN=1;
    BUZZER=0; ALARM_LED=0;
    TMOD=0x22; TH0=TL0=224; PT0=1; ET0=1; TR0=1;
    SCON=0x50; PCON&=0x7f; TH1=TL1=0xfd; TR1=1;
    T2CON=0; RCAP2H=TH2=0xfe; RCAP2L=TL2=0x33;
    ET2=1; TR2=1; EA=1;
}

/* 03 ADC0808：先等待EOC低再等高，故障时限时退出 */
u8 Adc_Read(u8 channel)
{
    u8 start, value;
    adc_ok=0; ADC_OE=0;
    ADC_A=channel&1; ADC_B=channel&2;
    ADC_C=(channel&4)!=0; ADC_ALE=1; ADC_START=1;
    _nop_(); _nop_(); _nop_();
    ADC_ALE=0;
    ADC_START=0;
    start=tick; /* ADC_TEST_POINT */
    while(ADC_EOC) if((u8)(tick-start)>=ADC_TIMEOUT_MS) return 0;
    while(!ADC_EOC) if((u8)(tick-start)>=ADC_TIMEOUT_MS) return 0;
    ADC_OE=1; _nop_(); _nop_(); value=P2; ADC_OE=0;
    adc_ok=1; return value;
}

/* 04 传感器换算：4.7k上拉+NTC10k/B4050；百分比仅代表ADC比例 */
static const s16 code ntc_x10[256] = {
    32767, 2532, 2202, 2005, 1868, 1763, 1680, 1610, 1551, 1499, 1454, 1413, 1376, 1343, 1312, 1284,
    1257, 1233, 1210, 1188, 1167, 1148, 1130, 1112, 1095, 1079, 1064, 1050, 1035, 1022, 1009, 996,
    984, 972, 961, 950, 939, 928, 918, 908, 898, 889, 880, 871, 862, 854, 845, 837,
    829, 821, 813, 806, 798, 791, 784, 777, 770, 763, 756, 750, 743, 737, 730, 724,
    718, 712, 706, 700, 694, 689, 683, 677, 672, 666, 661, 656, 650, 645, 640, 635,
    630, 625, 620, 615, 610, 605, 600, 595, 591, 586, 581, 577, 572, 568, 563, 559,
    554, 550, 545, 541, 537, 532, 528, 524, 520, 515, 511, 507, 503, 499, 495, 491,
    487, 482, 478, 474, 470, 466, 462, 459, 455, 451, 447, 443, 439, 435, 431, 427,
    424, 420, 416, 412, 408, 404, 401, 397, 393, 389, 386, 382, 378, 374, 370, 367,
    363, 359, 355, 352, 348, 344, 340, 337, 333, 329, 325, 322, 318, 314, 310, 306,
    303, 299, 295, 291, 287, 284, 280, 276, 272, 268, 264, 260, 256, 253, 249, 245,
    241, 237, 233, 229, 225, 221, 216, 212, 208, 204, 200, 196, 191, 187, 183, 179,
    174, 170, 165, 161, 157, 152, 147, 143, 138, 133, 129, 124, 119, 114, 109, 104,
    99, 94, 89, 83, 78, 73, 67, 62, 56, 50, 44, 38, 32, 26, 19, 13,
    6, 0, -7, -14, -22, -29, -37, -45, -53, -61, -70, -79, -89, -98, -109, -119,
    -130, -142, -155, -168, -182, -197, -214, -232, -251, -273, -299, -328, -364, -410, -477, 32767
};
u8 Percent(u8 raw) { return ((u16)raw*100+127)/255; }
void Sensors_Read(void)
{
    u8 raw;
    valid=0;
    raw=Adc_Read(0);
    if(adc_ok && raw!=0 && raw!=255) { temperature=ntc_x10[raw]; valid|=1; }
    gas=Percent(Adc_Read(1)); if(adc_ok) valid|=2;
    smoke=Percent(Adc_Read(2)); if(adc_ok) valid|=4;
}

/* 05 按键、报警回差与声光输出 */
void Control_Update(void)
{
    intrusion=0;
    if(!KEY_IN) { DelayMs(20); if(!KEY_IN) intrusion=1; }
    if(!(valid&1) || temperature<=TEMP_OFF) flags&=~1;
    else if(temperature>=TEMP_ON) flags|=1;
    if(!(valid&2) || gas<=GAS_OFF) flags&=~2;
    else if(gas>=GAS_ON) flags|=2;
    if(!(valid&4) || smoke<=SMOKE_OFF) flags&=~4;
    else if(smoke>=SMOKE_ON) flags|=4;
    flags&=7;
    if(intrusion) flags|=8;
    if(valid!=7) flags|=16;
    ALARM_LED=(flags!=0); sounding=(flags!=0);
}

/* 06 Nokia5110底层与字库：无帧缓存 */
static const u8 code digits[10][5] = {
{0x3E,0x51,0x49,0x45,0x3E},{0,0x42,0x7F,0x40,0},
{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
{0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E}};
static const u8 code letters[26][5] = {
{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},
{0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},
{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
{0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},
{0,0x41,0x7F,0x41,0},{0x20,0x40,0x41,0x3F,0x01},
{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},
{0x3E,0x41,0x41,0x41,0x3E},{0x7F,0x09,0x09,0x09,0x06},
{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
{0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},
{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},
{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43}};

void Lcd_Byte(u8 value, bit is_data)
{
    u8 i;
    LCD_CE=0; LCD_DC=is_data;
    for(i=0;i<8;++i) {
        LCD_CLK=0; LCD_DIN=(value&0x80)!=0;
        LCD_CLK=1; value<<=1;
    }
    LCD_CE=1;
}
void Lcd_Row(u8 row)
{
    Lcd_Byte(0x80,0); Lcd_Byte(0x40|row,0);
}
void Display_Init(void)
{
    u16 i;
    LCD_CE=1; LCD_CLK=0; LCD_RST=0; DelayMs(10); LCD_RST=1;
    Lcd_Byte(0x21,0); Lcd_Byte(0xb8,0); Lcd_Byte(4,0);
    Lcd_Byte(0x14,0); Lcd_Byte(0x20,0); Lcd_Byte(0x0c,0);
    Lcd_Row(0);
    for(i=0;i<504;++i) Lcd_Byte(0,1);
}

/* 07 共享输出：同一份格式化代码用于LCD和9600串口 */
void PutChar(char ch)
{
    u8 i,v;
    SBUF=ch; while(!TI) {} TI=0;
    if(ch<' ') return;
    for(i=0;i<5;++i) {
        v=0;
        if(ch>='0' && ch<='9') v=digits[ch-'0'][i];
        else if(ch>='A' && ch<='Z') v=letters[ch-'A'][i];
        else if(ch=='-') v=8;
        else if(ch=='.' && i==2) v=0x60;
        else if(ch=='=') v=0x14;
        else if(ch=='%') v=(i==0 || i==4)?0x63:8;
        Lcd_Byte(v,1);
    }
    Lcd_Byte(0,1);
}
void Text(const char code *p) { while(*p) PutChar(*p++); }
/* 最多4位整数，温度绝对值最大2532（单位0.1摄氏度）。 */
void Number(u16 n)
{
    u16 d=1000;
    bit started=0;
    do {
        if(n>=d || started || d==1) {
            PutChar('0'+n/d); n%=d; started=1;
        }
        d/=10;
    } while(d);
}
void EndRow(void) { Text("    \r\n"); }
void Display_Report(void)
{
    u16 n;
    Lcd_Row(0); Text("HOME MONITOR"); Text("\r\n");
    Lcd_Row(1); Text("T=");
    if(valid&1) {
        if(temperature<0) { PutChar('-'); n=-temperature; } else n=temperature;
        Number(n/10); PutChar('.'); PutChar('0'+n%10); PutChar('C');
    } else Text("ERR");
    EndRow();
    Lcd_Row(2); Text("GAS="); if(valid&2) { Number(gas); PutChar('%'); } else Text("ERR"); EndRow();
    Lcd_Row(3); Text("SMOKE="); if(valid&4) { Number(smoke); PutChar('%'); } else Text("ERR"); EndRow();
    Lcd_Row(4); Text("KEY="); Number(intrusion); EndRow();
    Lcd_Row(5); Text("ALM="); Number(flags); EndRow();
}

/* 08 主程序：读取、判断、显示和上报，循环间隔约200ms加执行耗时 */

/* I2C IO expansion, addresses 0x20 (inputs) and 0x21 (outputs). */
#define PCF_INPUT  0x40
#define PCF_OUTPUT 0x42
#define CURTAIN_OPEN  1
#define CURTAIN_CLOSE 2

static u8 output_shadow = 0xFF;
static u8 fall_latched, previous_fall;
static u8 previous_direction, curtain_age, light_request;
static u8 light_sample, light_valid, dark_count, bright_count;
static u8 io_status;

void I2C_Wait(void)
{
    _nop_(); _nop_(); _nop_(); _nop_();
}
void I2C_Start(void)
{
    I2C_SDA=1; I2C_SCL=1; I2C_Wait();
    I2C_SDA=0; I2C_Wait(); I2C_SCL=0;
}
void I2C_Stop(void)
{
    I2C_SDA=0; I2C_Wait(); I2C_SCL=1; I2C_Wait();
    I2C_SDA=1; I2C_Wait();
}
bit I2C_Send(u8 value)
{
    u8 i;
    bit ack;
    for(i=0;i<8;++i) {
        I2C_SDA=(value&0x80)!=0; value<<=1;
        I2C_Wait(); I2C_SCL=1; I2C_Wait(); I2C_SCL=0;
    }
    I2C_SDA=1; I2C_Wait(); I2C_SCL=1; I2C_Wait();
    ack=!I2C_SDA; I2C_SCL=0; return ack;
}
bit Expander_Write(u8 address,u8 value)
{
    bit ok;
    I2C_Start();
    ok=I2C_Send(address);
    if(ok) ok=I2C_Send(value);
    I2C_Stop(); return ok;
}
bit Expander_Read(u8 address,u8 *value)
{
    u8 i, data_byte=0;
    I2C_Start();
    if(!I2C_Send(address|1)) { I2C_Stop(); return 0; }
    I2C_SDA=1;
    for(i=0;i<8;++i) {
        I2C_Wait(); I2C_SCL=1; I2C_Wait();
        data_byte=(data_byte<<1)|I2C_SDA; I2C_SCL=0;
    }
    I2C_Wait(); I2C_SCL=1; I2C_Wait(); I2C_SCL=0; /* NACK */
    I2C_Stop(); *value=data_byte; return 1;
}

void Light_Update(void)
{
    if(!light_valid) { dark_count=0; bright_count=0; light_request=0; return; }
    if(light_sample>153) {
        bright_count=0;
        if(dark_count<12) ++dark_count;
        if(dark_count==12) light_request=CURTAIN_CLOSE;
    } else if(light_sample<77) {
        dark_count=0;
        if(bright_count<12) ++bright_count;
        if(bright_count==12) light_request=CURTAIN_OPEN;
    } else { dark_count=0; bright_count=0; }
}

void Linkage_Update(void)
{
    u8 a=0xFF, b=0xFF, desired=0, next=0xFF;
    io_status=Expander_Read(PCF_INPUT,&a);
    if(io_status) io_status=Expander_Read(PCF_OUTPUT,&b);
    if(io_status) {
        if(!(b&0x80) && !previous_fall) fall_latched=1;
        previous_fall=!(b&0x80);
        if(!(b&0x40)) fall_latched=0;
        if(!(a&0x02)) flags|=32;
        if(fall_latched) flags|=64;
        if(!(a&0x80) && !(a&0x01)) flags|=8;

        if(!(a&0x10) && (a&0x20)) desired=CURTAIN_OPEN;
        if(!(a&0x20) && (a&0x10)) desired=CURTAIN_CLOSE;
        if((a&0x30)==0x30 && !(b&0x20)) desired=light_request;
        if(desired!=previous_direction) { curtain_age=0; previous_direction=desired; }
        if(!(a&0x40) || (a&0x0C)==0 || curtain_age>=20
           || (desired==CURTAIN_OPEN && !(a&0x04))
           || (desired==CURTAIN_CLOSE && !(a&0x08))) desired=0;
        if(desired==CURTAIN_OPEN) next&=(u8)~0x06;
        if(desired==CURTAIN_CLOSE) next&=(u8)~0x05;
        if(desired!=0) ++curtain_age;
        if((valid&2) && (flags&2)) next&=(u8)~0x08;
        if(PIR_IN && light_request==CURTAIN_CLOSE) next&=(u8)~0x10;
    } else flags|=128;
    if(next!=output_shadow || !io_status) {
        /* Disable the curtain channel before changing bridge direction. */
        if((output_shadow&4)==0 && (next&4)==0 && ((next^output_shadow)&3))
            Expander_Write(PCF_OUTPUT,output_shadow|4);
        if(Expander_Write(PCF_OUTPUT,next)) output_shadow=next;
        else flags|=128;
    }
    ALARM_LED=(flags!=0); sounding=(flags!=0);
}

void Uart_Only(u8 value)
{
    SBUF=value; while(!TI) {} TI=0;
}
void Uart_Hex(u8 value)
{
    static const char code hex[]="0123456789ABCDEF";
    Uart_Only(hex[value>>4]); Uart_Only(hex[value&15]);
}
void Linkage_Report(void)
{
    /* This line goes to the serial terminal only. */
    Uart_Only('O'); Uart_Only('='); Uart_Hex(output_shadow);
    Uart_Only(' '); Uart_Only('L'); Uart_Only('='); Uart_Hex(light_sample);
    Uart_Only(' '); Uart_Only('I'); Uart_Only('='); Uart_Only('0'+io_status);
    Uart_Only('\r'); Uart_Only('\n');
}

void main(void)
{
    System_Init(); PIR_IN=1; I2C_SCL=1; I2C_SDA=1;
    Expander_Write(PCF_INPUT,0xFF); Expander_Write(PCF_OUTPUT,0xFF); Display_Init();
    while(1) {
        Sensors_Read(); light_sample=Adc_Read(3); light_valid=adc_ok;
        Control_Update(); Light_Update(); Linkage_Update(); Display_Report(); Linkage_Report(); DelayMs(SAMPLE_MS);
    }
}
