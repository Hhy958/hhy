#include "GUI.h"
#include "GUIDRV_FlexColor.h"
#include "bsp_ili9341_lcd.h"

#define XSIZE_PHYS  240
#define YSIZE_PHYS  320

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
