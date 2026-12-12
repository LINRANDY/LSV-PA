#ifndef FANOUT_AWARE_OPTIMIZER_H
#define FANOUT_AWARE_OPTIMIZER_H

#include "base/abc/abc.h"
#include <vector>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <cstdlib>

constexpr int SIM_WORDS = 16; // 1024-bit 平行隨機模擬

struct OptimizerConfig {
    int maxFanoutLimit = 16;        // 扇出上限門禁
    int localWindowSize = 3;        // 祖先葉節點搜尋距離
    int maxDivisorCandidates = 48;  // 單一目標節點候選上限
    double alpha = 2.0;             // 面積收益權重
    double beta = 0.0;              // 關鍵延遲權重
    double gamma = 0.5;             // 全域扇出懲罰權重
    int nConflictLimit = 200;       // SAT 解算器衝突次數上限
};

struct OdcCandidate {
    Abc_Obj_t* pDivisor;
    bool fCompl;
    int iFanin;         // 替換目標腳位 (0 或 1)
    bool fCanKillOld;   // 舊扇入是否可連鎖消滅 (Fanout == 1)
    int oldFaninDelay;  // 舊扇入到達時間
    int divisorAT;      // 候選除數到達時間
    int divisorFanout;  // 候選除數當前扇出數
    int topoLevel;      // 拓撲階層

    bool operator<(const OdcCandidate& other) const {
        if (fCanKillOld != other.fCanKillOld) {
            return fCanKillOld > other.fCanKillOld;
        }
        if (divisorFanout != other.divisorFanout) {
            return divisorFanout < other.divisorFanout;
        }
        if (divisorAT != other.divisorAT) {
            return divisorAT < other.divisorAT;
        }
        return topoLevel < other.topoLevel;
    }
};

class FanoutAwareOptimizer {
public:
    FanoutAwareOptimizer(Abc_Ntk_t* pNtk, const OptimizerConfig& config);
    ~FanoutAwareOptimizer() = default;

    bool RunOptimization();

private:
    // 除數收集與門禁剪枝
    void CollectGlobalDivisors(Abc_Obj_t* pTarget, std::vector<Abc_Obj_t*>& vDivisors);
    bool PassEarlyPruning(Abc_Obj_t* pTarget, Abc_Obj_t* pDivisor);
    bool IsInTfo(Abc_Obj_t* pTarget, Abc_Obj_t* pDivisor);
    void SafePatchFanin(Abc_Obj_t* pObj, int iFanin, Abc_Obj_t* pOldFanin, Abc_Obj_t* pNewFanin, int newCompl);

    // 局部 ODC 視窗、增量模擬與 SAT 反例回饋
    void CollectDownstreamRoots(Abc_Obj_t* pTarget, Vec_Ptr_t* vRoots);
    void InitSimulation();
    void UpdateSimulationTfo(Abc_Obj_t* pTarget);
    void RecordCounterexample(const int* pModel);
    bool CheckOdcSimulationMatch(Abc_Obj_t* pTarget, Abc_Obj_t* pDivisor, bool fCompl, int iFanin, const Vec_Ptr_t* vRoots);
    bool CheckFeasibilityOdcWindow(Abc_Obj_t* pTarget, Abc_Obj_t* pOldFanin, Abc_Obj_t* pDivisor, bool fCompl, int iFanin, Vec_Ptr_t* vRoots);
    bool TrySubstitutionWithPriority(Abc_Obj_t* pTarget, const std::vector<Abc_Obj_t*>& vDivisors, Abc_Obj_t* pProtectedNode = nullptr);

    // 受控 RAR 結構擾動與蘊含分析
    bool IsImpliedBitParallel(Abc_Obj_t* pTarget, Abc_Obj_t* pHelper, bool fHelperCompl) const;
    bool TryRarPerturbation(Abc_Obj_t* pTarget);

    // STA 靜態時序分析、局部增量延遲與 Mapper 感知成本評估
    void   ComputeTimingAnalysis(std::vector<int>& vAT, std::vector<int>& vRT, std::vector<int>& vSlack, int& maxDelay);
    int    EvaluateIncrementalDelay(Abc_Obj_t* pTarget, Abc_Obj_t* pOldFanin, Abc_Obj_t* pDivisor, std::unordered_map<int, int>& outTempAT);
    double EvaluateMapperAffinityBonus(Abc_Obj_t* pTarget, int iFanin, Abc_Obj_t* pDivisor) const;
    int    ComputeTotalFanoutPenalty();
    double EvaluateGain(int deltaNodes, int deltaDelay, int deltaFanoutPenalty, double mapperBonus = 0.0);
    bool   IsOnCriticalPath(Abc_Obj_t* pObj) const;

    Abc_Ntk_t* pNtk_;
    OptimizerConfig config_;

    std::vector<int> vArrivalTimes_;
    std::vector<int> vRequiredTimes_;
    std::vector<int> vSlack_;
    int globalCriticalDelay_;

    std::vector<std::vector<uint64_t>> vSim_;
    int simSlotCursor_; // SAT 反例 Round-Robin 覆寫游標 (0 ~ 1023)
};

#endif // FANOUT_AWARE_OPTIMIZER_H