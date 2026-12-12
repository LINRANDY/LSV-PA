#include "base/main/main.h"
#include "base/main/mainInt.h"
#include "map/mio/mio.h"
#include "fanout_aware_optimizer.h"
#include "post_map_buffer.h"

// =========================================================================
// 第一、二階段指令：transduction_2027 (AIG 層級局部 ODC 替換與扇出感知優化)
// =========================================================================
static int Ext_CommandTransduction2027(Abc_Frame_t* pAbc, int argc, char** argv) {
    Abc_Ntk_t* pNtk = Abc_FrameReadNtk(pAbc);
    int c;
    OptimizerConfig config;

    Extra_UtilGetoptReset();
    while ((c = Extra_UtilGetopt(argc, argv, "a:b:g:F:W:h")) != EOF) {
        switch (c) {
            case 'a':
                config.alpha = atof(globalUtilOptarg);
                break;
            case 'b':
                config.beta = atof(globalUtilOptarg);
                break;
            case 'g':
                config.gamma = atof(globalUtilOptarg);
                break;
            case 'F':
                config.maxFanoutLimit = atoi(globalUtilOptarg);
                break;
            case 'W':
                config.localWindowSize = atoi(globalUtilOptarg);
                break;
            case 'h':
            default:
                goto usage;
        }
    }

    if (!pNtk) {
        Abc_Print(-1, "Error: Empty network.\n");
        return 1;
    }

    if (!Abc_NtkIsStrash(pNtk)) {
        Abc_Print(-1, "Error: Network must be in AIG format (run 'strash' first).\n");
        return 1;
    }

    Abc_Print(1, "[IWLS2027] Starting Fanout-Aware Transduction Optimization...\n");
    Abc_Print(1, "           Config: alpha=%.2f, beta=%.2f, gamma=%.2f, maxF=%d, window=%d\n",
              config.alpha, config.beta, config.gamma, config.maxFanoutLimit, config.localWindowSize);

    {
        FanoutAwareOptimizer optimizer(pNtk, config);
        bool fSuccess = optimizer.RunOptimization();

        if (fSuccess) {
            Abc_Print(1, "[IWLS2027] Circuit successfully optimized and restructured.\n");
        } else {
            Abc_Print(1, "[IWLS2027] No beneficial substitutions found under current constraints.\n");
        }
    }

    return 0;

usage:
    Abc_Print(-2, "usage: transduction_2027 [-a <num>] [-b <num>] [-g <num>] [-F <num>] [-W <num>] [-h]\n");
    Abc_Print(-2, "\t-a <num> : Area (nodes) gain weight [default = 1.0]\n");
    Abc_Print(-2, "\t-b <num> : Critical delay penalty weight [default = 5.0]\n");
    Abc_Print(-2, "\t-g <num> : Fanout penalty weight [default = 2.0]\n");
    Abc_Print(-2, "\t-F <num> : Maximum allowed fanout threshold [default = 8]\n");
    Abc_Print(-2, "\t-W <num> : Local topological window limit [default = 3]\n");
    Abc_Print(-2, "\t-h       : Print command usage\n");
    return 1;
}

// =========================================================================
// 第三階段指令：buffer_2027 (Post-Mapping b=3 關鍵路徑反相緩衝樹與極性吸收)
// =========================================================================
static int Ext_CommandBuffer2027(Abc_Frame_t* pAbc, int argc, char** argv) {
    Abc_Ntk_t* pNtk = Abc_FrameReadNtk(pAbc);
    int c;
    BufferConfig cfg;

    Extra_UtilGetoptReset();
    while ((c = Extra_UtilGetopt(argc, argv, "F:B:S:O:h")) != EOF) {
        switch (c) {
            case 'F':
                cfg.fanoutThreshold = atoi(globalUtilOptarg);
                break;
            case 'B':
                cfg.branchFactor = atoi(globalUtilOptarg);
                break;
            case 'S':
                cfg.slackMargin = atoi(globalUtilOptarg);
                break;
            case 'O':
                cfg.maxAreaOverhead = atof(globalUtilOptarg);
                break;
            case 'h':
            default:
                goto usage;
        }
    }

    if (!pNtk) {
        Abc_Print(-1, "Error: Empty network.\n");
        return 1;
    }

    if (!Abc_NtkIsMappedLogic(pNtk)) {
        Abc_Print(-1, "Error: Network must be mapped with a genlib (run 'map' first).\n");
        return 1;
    }

    {
        Mio_Library_t* pLib = (Mio_Library_t*)Abc_FrameReadLibGen();
        if (!pLib) {
            Abc_Print(-1, "Error: No standard cell library loaded (run 'read_library iwls27.genlib' first).\n");
            return 1;
        }

        Abc_Print(1, "[IWLS2027] Starting Post-Mapping Buffering & Polarity Absorption...\n");
        Abc_Print(1, "           Config: fanoutThresh=%d, branch=%d, slackMargin=%d, maxAreaOverhead=%.1f%%\n",
                cfg.fanoutThreshold, cfg.branchFactor, cfg.slackMargin, cfg.maxAreaOverhead * 100.0);

        {
            PostMapBufferOptimizer bufOpt(pNtk, pLib, cfg);
            bool fBuffered = bufOpt.Run();

            if (fBuffered) {
                Abc_Print(1, "[IWLS2027] Post-mapping buffer trees inserted and verified.\n");
            } else {
                Abc_Print(1, "[IWLS2027] No critical high-fanout nets required buffering.\n");
            }
        }
    }

    return 0;

usage:
    Abc_Print(-2, "usage: buffer_2027 [-F <num>] [-B <num>] [-S <num>] [-O <num>] [-h]\n");
    Abc_Print(-2, "\t-F <num> : Minimum fanout threshold to trigger buffering [default = 5]\n");
    Abc_Print(-2, "\t-B <num> : Branching factor b for inverter tree [default = 3]\n");
    Abc_Print(-2, "\t-S <num> : Maximum slack threshold for target nets [default = 1]\n");
    Abc_Print(-2, "\t-O <num> : Maximum allowed area overhead ratio [default = 0.08]\n");
    Abc_Print(-2, "\t-h       : Print command usage\n");
    return 1;
}

// =========================================================================
// ABC 外部套件統一初始化與註冊區
// =========================================================================
static void init(Abc_Frame_t* pAbc) {
    // 兩個指令都會修改網路結構，最後一個參數 fChanges 皆設為 1
    Cmd_CommandAdd(pAbc, "IWLS2027", "transduction_2027", Ext_CommandTransduction2027, 1);
    Cmd_CommandAdd(pAbc, "IWLS2027", "buffer_2027",       Ext_CommandBuffer2027,       1);
}

static void destroy(Abc_Frame_t* pAbc) {
}

static Abc_FrameInitializer_t frame_initializer = { init, destroy };

struct PackageRegistrationManager {
    PackageRegistrationManager() {
        Abc_FrameAddInitializer(&frame_initializer);
    }
} s_IwlsPackageRegistrationManager;