#ifndef LV_CONF_USER_H_
#define LV_CONF_USER_H_

/** Build the demos */
#define LV_BUILD_DEMOS 1

/* Required for LVGL Pro projects */
#define LV_USE_OBJ_NAME 1
#define LV_USE_TRANSLATION 1

#if LV_BUILD_DEMOS
    /** Show some widgets. This might be required to increase `LV_MEM_SIZE`. */
    #define LV_USE_DEMO_WIDGETS 1

    /** Benchmark your system */
    #define LV_USE_DEMO_BENCHMARK 0

#endif

#define LV_USE_DRAW_SW_ASM     LV_DRAW_SW_ASM_NEON

#define LV_USE_SYSMON 1
#define LV_USE_PERF_MONITOR 1
#define LV_USE_MEM_MONITOR 1

#define LV_USE_LOG 1

#if LV_USE_LOG
    #define LV_LOG_PRINTF 1
#endif

#endif /* LV_CONF_USER_H_ */
