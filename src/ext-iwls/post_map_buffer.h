#ifndef POST_MAP_BUFFER_H
#define POST_MAP_BUFFER_H

#include "base/abc/abc.h"
#include "map/mio/mio.h"
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <cmath>
#include <cstdint>

struct BufferConfig {
    int fanoutThreshold = 5;       // 觸發分流的最小扇出門檻 F >= 5
    int branchFactor    = 3;       // 大會規範最佳分支度 b = 3
    int slackMargin     = 1;       // 僅針對 Slack <= 1 的關鍵/次關鍵網進行緩衝
    double maxAreaOverhead = 0.08; // 允許最大面積膨脹比例 (預設 8%)
};

struct SubNetEntry;

class PostMapBufferOptimizer {
public:
    PostMapBufferOptimizer(Abc_Ntk_t* pNtk, Mio_Library_t* pLib, const BufferConfig& cfg);
    bool Run();

private:
    Abc_Ntk_t* pNtk_;
    Mio_Library_t* pLib_;
    Mio_Gate_t* pGateInv_;
    BufferConfig cfg_;

    std::vector<int> vAT_;
    std::vector<int> vRT_;
    std::vector<int> vSlack_;
    int maxDelay_;

    int GetGateIntrinsicDelay(Mio_Gate_t* pGate) const;
    void ComputeMappedSTA();
    double ComputeMappedArea() const;
    int ComputeMffcArea(Abc_Obj_t* pRoot) const;

    // 查詢某個邏輯閘的對偶閘 (AOI <-> OAI, NAND <-> NOR)
    Mio_Gate_t* GetDualGate(Mio_Gate_t* pGate) const;

    // 尋找網表中是否已有現成驅動 ~pSrc 的 INV 閘 (排除指定跳過節點)
    Abc_Obj_t* FindExistingInv(Abc_Obj_t* pSrc, Abc_Obj_t* pExclude = nullptr) const;

    // 評估修改後的全域與局部到達時間 (不破壞現有陣列，回傳新的全域最大延遲)
    int EvaluateModifiedDelay(const std::vector<Abc_Obj_t*>& vSeeds, int& outLocalWorstAT) const;

    // 針對單一高扇出關鍵節點建立 b=3 反相緩衝樹，啟用對偶極性吸收並附帶延遲回滾保護
    bool BufferAndAbsorbNode(Abc_Obj_t* pDriver);

    std::vector<Abc_Obj_t*> FindDependencyCut(
        Abc_Obj_t* pTarget,
        const std::vector<Abc_Obj_t*>& vDivisors,
        const std::unordered_map<int, uint64_t>& phiMap,
        int simBits,
        int maxCutSize,
        int maxAttempts) const;
    bool ResynthesizeWithDependencyCut(
        Abc_Obj_t* pTarget,
        const std::vector<Abc_Obj_t*>& vDivisors,
        const std::unordered_map<int, uint64_t>& phiMap,
        int simBits,
        const std::unordered_map<uint16_t, SubNetEntry>& pClassDb);

    // 全圖安全垃圾回收，清除所有扇出為 0 的懸空閘 (避免無效面積計費)
    int SweepDanglingGates();
};

#endif // POST_MAP_BUFFER_H