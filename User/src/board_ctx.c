#include "board_ctx.h"
#include <string.h>

BoardCtx_t g_board;

void BoardCtx_Init(void)
{
  memset((void *)&g_board, 0, sizeof(g_board));
}
