# Coding rules — YS32MD220E6S7 open FOC (future library)

1. **Knobs in macros** — `foc_cfg.h`
2. **Runtime state in `g_foc`** — one system struct (`foc_system.h`); Watch add `g_foc` only.
3. **No HW divider** — Q-format in `foc_qmath.h`; no `/` `%` in ISR.
4. **ASCII comments** in `.c/.h`.
5. New stages: add members to `FocSystem_t` (e.g. `g_foc.svm`), keep APIs operating on `g_foc`.
