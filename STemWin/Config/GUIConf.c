#include "GUI.h"

/* Memory pool used by STemWin (internal SRAM).
 * 12KB is enough for the simple pages drawn by this project. */
#define GUI_NUMBYTES (12 * 1024)

static U32 extMem[GUI_NUMBYTES / 4];

void GUI_X_Config(void)
{
    GUI_ALLOC_AssignMemory(extMem, GUI_NUMBYTES);
}
