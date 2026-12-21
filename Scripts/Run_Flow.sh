#!/bin/bash
# Route ONE cell and draw it.
#   ./Scripts/Run_Flow.sh [cell.rect | cell name] [extra Route options]
#   ./Scripts/Run_Flow.sh                                        (default cell: MUX2X1)
#   ./Scripts/Run_Flow.sh Test_Cells/gffx0.rect
#   SAM_DEPTH=3 ./Scripts/Run_Flow.sh Test_Cells/gffx0.rect      (search switches work as usual)
# Result: Output_Rects/<cell>.rect and Output_Rects/<cell>.pdf (needs python3 + matplotlib). Run from the folder containing SAM_Route.cpp.
cell=${1:-Test_Cells/_0_0syn_0_0MUX2X1.rect}; [ $# -gt 0 ] && shift
g++ -std=c++17 -O2 SAM_Route.cpp -o Route || exit 1
SAM_DEBUG=summary ./Route -i "$cell" -o Output_Rects -l polysilicon,m2 -p "$@"
