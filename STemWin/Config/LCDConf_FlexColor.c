#include "GUI.h"
#include "GUIDRV_FlexColor.h"
#include "bsp_ili9341_lcd.h"

#define XSIZE_PHYS  240
#define YSIZE_PHYS  320

/* XPT2046 原厂标定参数（野火指南者 3.2 寸屏，横竖方向与显示一致） */
#define TOUCH_AD_TOP     3670
#define TOUCH_AD_BOTTOM  223
#define TOUCH_AD_LEFT    208
#define TOUCH_AD_RIGHT   3492

#ifndef VXSIZE_PHYS
  #define VXSIZE_PHYS XSIZE_PHYS
#endif
#ifndef VYSIZE_PHYS
  #define VYSIZE_PHYS YSIZE_PHYS
#endif

static void LcdWriteReg(U16 Data)
{
    macFSMC_ILI9341_REG = Data;
}

static void LcdWriteData(U16 Data)
{
    macFSMC_ILI9341_RAM = Data;
}

static void LcdWriteDataMultiple(U16 *pData, int NumItems)
{
    while (NumItems--)
    {
        macFSMC_ILI9341_RAM = *pData++;
    }
}

static void LcdReadDataMultiple(U16 *pData, int NumItems)
{
    while (NumItems--)
    {
        *pData++ = macFSMC_ILI9341_RAM;
    }
}

void LCD_X_Config(void)
{
    GUI_DEVICE *pDevice;
    CONFIG_FLEXCOLOR Config = {0};
    GUI_PORT_API PortAPI = {0};

    if (lcdid == LCDID_ST7789V)
    {
        pDevice = GUI_DEVICE_CreateAndLink(GUIDRV_FLEXCOLOR, GUICC_M565, 0, 0);
    }
    else
    {
        pDevice = GUI_DEVICE_CreateAndLink(GUIDRV_FLEXCOLOR, GUICC_565, 0, 0);
    }

    LCD_SetSizeEx(0, XSIZE_PHYS, YSIZE_PHYS);
    LCD_SetVSizeEx(0, VXSIZE_PHYS, VYSIZE_PHYS);

    Config.FirstCOM       = 0;
    Config.FirstSEG       = 0;
    Config.Orientation    = GUI_MIRROR_Y | GUI_MIRROR_X;
    Config.NumDummyReads  = 2;

    GUIDRV_FlexColor_Config(pDevice, &Config);

    PortAPI.pfWrite16_A0  = LcdWriteReg;
    PortAPI.pfWrite16_A1  = LcdWriteData;
    PortAPI.pfWriteM16_A1 = LcdWriteDataMultiple;
    PortAPI.pfReadM16_A1  = LcdReadDataMultiple;
    GUIDRV_FlexColor_SetFunc(pDevice, &PortAPI,
                             GUIDRV_FLEXCOLOR_F66709,
                             GUIDRV_FLEXCOLOR_M16C0B16);

    /* 触摸方向与 LCD 镜像方向保持一致，再写入 XPT2046 原厂标定值 */
    GUI_TOUCH_SetOrientation((unsigned)((GUI_MIRROR_X * LCD_GetMirrorXEx(0)) |
                                        (GUI_MIRROR_Y * LCD_GetMirrorYEx(0)) |
                                        (GUI_SWAP_XY  * LCD_GetSwapXYEx(0))));
    GUI_TOUCH_Calibrate(GUI_COORD_X, 0, XSIZE_PHYS - 1, TOUCH_AD_RIGHT, TOUCH_AD_LEFT);
    GUI_TOUCH_Calibrate(GUI_COORD_Y, 0, YSIZE_PHYS - 1, TOUCH_AD_BOTTOM, TOUCH_AD_TOP);
}

int LCD_X_DisplayDriver(unsigned LayerIndex, unsigned Cmd, void *pData)
{
    (void)LayerIndex;
    (void)pData;

    switch (Cmd)
    {
    case LCD_X_INITCONTROLLER:
        ILI9341_Init();
        return 0;
    default:
        return -1;
    }
}
