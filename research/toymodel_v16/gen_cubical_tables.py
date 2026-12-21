#!/usr/bin/env python3
"""Write cubical_tables.h (the boundary of the 4-cube, the cube and the np-bubble templates) from t16_cubical.py, for cubical.c."""
import sys
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import t16_cubical as Q
F = Q.FACETS
fi = {f: i for i, f in enumerate(F)}
L = []
L.append("/* generated from t16_cubical.py by gen_tables: the boundary of the 4-cube, the cube, the np-bubble templates */")
L.append("static const int FV[8][8] = {%s};" % ",".join("{%s}" % ",".join(map(str, Q.FV[f])) for f in F))
L.append("static const int NEIGH[8][6] = {%s};" % ",".join("{%s}" % ",".join(str(fi[g]) for g in Q.NEIGH[f]) for f in F))
L.append("static const int CF[6][4] = {%s};" % ",".join("{%s}" % ",".join(map(str, fc[0])) for fc in Q.CUBE_FACES))
L.append("static const int CF_AX[6] = {%s};" % ",".join(str(fc[1]) for fc in Q.CUBE_FACES))
L.append("static const int CE[12][3] = {%s};" % ",".join("{%d,%d,%d}" % e for e in Q.CUBE_EDGES))
L.append("static const int SYMS[48][8] = {%s};" % ",".join("{%s}" % ",".join(map(str, g)) for g in Q.SYMS))
def arr(name, rows, width, pad=-1, maxn=24):
    return rows
for m in range(1, 8):
    I = Q.INFO[m]
    L.append("static const int T%d_C[] = {%s};" % (m, ",".join(str(fi[f]) for f in I["C"])))
    L.append("static const int T%d_COMP[] = {%s};" % (m, ",".join(str(fi[f]) for f in I["comp"])))
    L.append("static const int T%d_IV[] = {%s};" % (m, ",".join("%d,%d" % (v, I["deg_v"][v]) for v in I["interior_v"]) or "-1"))
    L.append("static const int T%d_IE[] = {%s};" % (m, ",".join("%d,%d,%d" % (e[0], e[1], I["deg_e"][e]) for e in I["interior_e"]) or "-1"))
    L.append("static const int T%d_NV[] = {%s};" % (m, ",".join(map(str, I["new_v"])) or "-1"))
    L.append("static const int T%d_ONE[] = {%s};" % (m, ",".join("%d,%d" % tuple(e) for e in I["old_new_e"]) or "-1"))
    L.append("static const int T%d_ONS[] = {%s};" % (m, ",".join("%d,%d,%d,%d" % tuple(q) for q in I["old_new_s"]) or "-1"))
L.append("typedef struct { int m, nc, ncomp, niv, nie, nnv, none, nons; const int *C, *COMP, *IV, *IE, *NV, *ONE, *ONS; } Tmpl;")
L.append("static const Tmpl TM[8] = {{0}," + ",".join(
    "{%d,%d,%d,%d,%d,%d,%d,%d,T%d_C,T%d_COMP,T%d_IV,T%d_IE,T%d_NV,T%d_ONE,T%d_ONS}" % (
        m, len(Q.INFO[m]["C"]), len(Q.INFO[m]["comp"]), len(Q.INFO[m]["interior_v"]), len(Q.INFO[m]["interior_e"]), len(Q.INFO[m]["new_v"]),
        len(Q.INFO[m]["old_new_e"]), len(Q.INFO[m]["old_new_s"]), m, m, m, m, m, m, m) for m in range(1, 8)) + "};")
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "cubical_tables.h"), "w").write("\n".join(L) + "\n")
print("ok", len(L))
