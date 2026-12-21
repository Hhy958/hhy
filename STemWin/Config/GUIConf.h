#ifndef GUICONF_H
#define GUICONF_H

#define GUI_NUM_LAYERS            1

#ifdef OS_SUPPORT
  #define GUI_OS                  (1)
#else
  #define GUI_OS                  (0)
#endif

#define GUI_SUPPORT_TOUCH         (0)
#define GUI_SUPPORT_MOUSE         (0)
#define GUI_DEFAULT_FONT          &GUI_Font8x16

#define GUI_WINSUPPORT            (1)
#define GUI_SUPPORT_MEMDEV        (1)
#define GUI_SUPPORT_DEVICES       (1)
#define GUI_USE_ARGB              (1)

#endif
