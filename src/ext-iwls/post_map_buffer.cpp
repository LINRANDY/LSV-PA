#include "post_map_buffer.h"
#include "base/main/main.h"
#include <algorithm>
#include <array>
#include <cassert>
#include <cstring>
#include <functional>
#include <numeric>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>

// ============================================================================
// 4-Input P-Class 資料庫結構與變數排列工具（ASP-DAC '25 Sec. 3.1 & 3.2）
// ============================================================================
static uint16_t PermuteTruth16(uint16_t tt, const std::array<int, 4>& perm) {
    uint16_t res = 0;
    for (int newM = 0; newM < 16; ++newM) {
        int oldM = 0;
        for (int i = 0; i < 4; ++i) {
            int bit = (newM >> i) & 1;
            oldM |= (bit << perm[i]);
        }
        if ((tt >> oldM) & 1) {
            res |= (1u << newM);
        }
    }
    return res;
}

static uint16_t ComputePCanonical(uint16_t tt, std::array<int, 4>& outPerm) {
    std::array<int, 4> p = {0, 1, 2, 3};
    uint16_t best = 0xFFFF;
    outPerm = p;
    do {
        uint16_t cur = PermuteTruth16(tt, p);
        if (cur < best) {
            best = cur;
            outPerm = p;
        }
    } while (std::next_permutation(p.begin(), p.end()));
    return best;
}

struct SubNetEntry {
    int area = 999999;
    int intrinsicDelay = 999999;
    Mio_Gate_t* pOutGate = nullptr;
    // 每個輸出腳位 p 可直連輸入變數 (inVar[p] >= 0)，或由一顆前級閘驅動 (inGates[p] != nullptr)
    std::array<int, 6> directVar = {-1, -1, -1, -1, -1, -1};
    std::array<Mio_Gate_t*, 6> inGates = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
    std::array<std::array<int, 6>, 6> inGateVars{};
};

struct PClassMatch {
    bool found = false;
    uint16_t canonTruth = 0;
    std::array<int, 4> perm = {0, 1, 2, 3};
    SubNetEntry bestNet;
};

// 初始化 iwls27.genlib 的 4-input P-Class 最小面積資料庫（單閘 + 帶 INV 前級兩級網路）
static std::unordered_map<uint16_t, SubNetEntry> BuildLibraryPClassDb(Mio_Library_t* pLib) {
    std::unordered_map<uint16_t, SubNetEntry> db;
    if (!pLib) return db;

    static const std::array<uint16_t, 4> kVarTT = {0xAAAA, 0xCCCC, 0xF0F0, 0xFF00};
    Mio_Gate_t* pGateInv = Mio_LibraryReadInv(pLib);

    auto tryRegister = [&](uint16_t rawTT, const SubNetEntry& rawCand) {
        std::array<int, 4> dummyPerm{};
        uint16_t canon = ComputePCanonical(rawTT, dummyPerm);

        // dummyPerm[canon_var] = raw_var，因此 raw_var 對應的 canon_var 為 invPerm[raw_var]
        std::array<int, 4> invPerm{};
        for (int i = 0; i < 4; ++i) {
            invPerm[dummyPerm[i]] = i;
        }

        SubNetEntry cand = rawCand;
        for (int p = 0; p < 6; ++p) {
            if (cand.directVar[p] >= 0) {
                cand.directVar[p] = invPerm[cand.directVar[p]];
            }
            if (cand.inGates[p] != nullptr) {
                cand.inGateVars[p][0] = invPerm[cand.inGateVars[p][0]];
            }
        }

        auto it = db.find(canon);
        if (it == db.end() || cand.area < it->second.area ||
            (cand.area == it->second.area && cand.intrinsicDelay < it->second.intrinsicDelay)) {
            db[canon] = cand;
        }
    };

    // 註冊常數 0 與常數 1
    Mio_Gate_t* pGate0 = Mio_LibraryReadConst0(pLib);
    Mio_Gate_t* pGate1 = Mio_LibraryReadConst1(pLib);
    if (pGate0) {
        SubNetEntry e; e.area = 0; e.intrinsicDelay = 0; e.pOutGate = pGate0;
        tryRegister(0x0000, e);
    }
    if (pGate1) {
        SubNetEntry e; e.area = 0; e.intrinsicDelay = 0; e.pOutGate = pGate1;
        tryRegister(0xFFFF, e);
    }

    // 遍歷庫中所有 <= 4 輸入的標準閘，枚舉輸入變數指派（含正/反相輸入）
    Mio_Gate_t* pGate;
    Mio_LibraryForEachGate(pLib, pGate) {
        int nPins = Mio_GateReadPinNum(pGate);
        if (nPins <= 0 || nPins > 4) continue;

        word uTruth = Mio_GateReadTruth(pGate);
        int baseArea = (int)std::round(Mio_GateReadArea(pGate));
        int baseDelay = (int)std::round(Mio_GateReadPinDelay(pGate, 0)) + 1;

        // 每個腳位可選擇 4 個變數的正極性 (0..3) 或反極性 (4..7，需花一顆 INV 面積 +2)
        int totalChoices = 1;
        for (int p = 0; p < nPins; ++p) totalChoices *= 8;

        for (int code = 0; code < totalChoices; ++code) {
            int tmp = code;
            std::array<int, 4> varIdx{};
            std::array<bool, 4> isInv{};
            std::array<bool, 4> invUsed = {false, false, false, false};

            for (int p = 0; p < nPins; ++p) {
                int c = tmp % 8;
                tmp /= 8;
                varIdx[p] = c % 4;
                isInv[p] = (c >= 4);
                if (isInv[p]) invUsed[varIdx[p]] = true;
            }

            // 計算此組接線的 16-bit 真值表
            uint16_t tt = 0;
            for (int m = 0; m < 16; ++m) {
                int gMin = 0;
                for (int p = 0; p < nPins; ++p) {
                    int bit = (kVarTT[varIdx[p]] >> m) & 1;
                    if (isInv[p]) bit ^= 1;
                    gMin |= (bit << p);
                }
                if ((uTruth >> gMin) & 1ULL) tt |= (1u << m);
            }

            int extraInvCnt = 0;
            for (int v = 0; v < 4; ++v) {
                if (invUsed[v]) extraInvCnt++;
            }
            if (extraInvCnt > 0 && !pGateInv) continue;

            SubNetEntry entry;
            entry.area = baseArea + extraInvCnt * 2;
            entry.intrinsicDelay = baseDelay + (extraInvCnt > 0 ? 1 : 0);
            entry.pOutGate = pGate;
            for (int p = 0; p < nPins; ++p) {
                if (!isInv[p]) {
                    entry.directVar[p] = varIdx[p];
                } else {
                    entry.inGates[p] = pGateInv;
                    entry.inGateVars[p][0] = varIdx[p];
                }
            }
            tryRegister(tt, entry);
        }
    }
    return db;
}

PostMapBufferOptimizer::PostMapBufferOptimizer(Abc_Ntk_t* pNtk, Mio_Library_t* pLib, const BufferConfig& cfg)
    : pNtk_(pNtk), pLib_(pLib), cfg_(cfg), maxDelay_(0) {
    pGateInv_ = Mio_LibraryReadInv(pLib_);
}

int PostMapBufferOptimizer::GetGateIntrinsicDelay(Mio_Gate_t* pGate) const {
    if (!pGate) return 0;
    if (Mio_GateReadPinNum(pGate) == 0) return 0;
    double blockDelay = Mio_GateReadPinDelay(pGate, 0);
    return (int)std::round(blockDelay) + 1;
}

// 嚴格符合 IWLS 2027 規範的面積計算（包含 dangling cells）
double PostMapBufferOptimizer::ComputeMappedArea() const {
    double totalArea = 0.0;
    Abc_Obj_t* pObj;
    int i;
    Abc_NtkForEachNode(pNtk_, pObj, i) {
        Mio_Gate_t* pGate = (Mio_Gate_t*)pObj->pData;
        if (pGate) {
            totalArea += Mio_GateReadArea(pGate);
        }
    }
    return totalArea;
}

// 計算若替換 pRoot 時，其 MFFC 內可被回收的總閘面積（IWLS 2027 電晶體數）
int PostMapBufferOptimizer::ComputeMffcArea(Abc_Obj_t* pRoot) const {
    if (!pRoot || !Abc_ObjIsNode(pRoot)) return 0;
    std::unordered_map<int, int> refCount;
    int savedArea = 0;

    auto deref = [&](auto& self, Abc_Obj_t* pNode) -> void {
        if (!pNode || !Abc_ObjIsNode(pNode)) return;
        Mio_Gate_t* pGate = (Mio_Gate_t*)pNode->pData;
        if (pGate) {
            savedArea += (int)std::round(Mio_GateReadArea(pGate));
        }
        Abc_Obj_t* pFanin;
        int k;
        Abc_ObjForEachFanin(pNode, pFanin, k) {
            if (!Abc_ObjIsNode(pFanin)) continue;
            if (!refCount.count(pFanin->Id)) {
                refCount[pFanin->Id] = Abc_ObjFanoutNum(pFanin);
            }
            refCount[pFanin->Id]--;
            if (refCount[pFanin->Id] == 0) {
                self(self, pFanin);
            }
        }
    };

    deref(deref, pRoot);
    return savedArea;
}

// 論文 Algorithm 1：確定性依賴割集搜尋（已加入安全邊界防護與統一排版）
std::vector<Abc_Obj_t*> PostMapBufferOptimizer::FindDependencyCut(
    Abc_Obj_t* pTarget,
    const std::vector<Abc_Obj_t*>& vDivisors,
    const std::unordered_map<int, uint64_t>& phiMap,
    int simBits,
    int maxCutSize,
    int maxAttempts) const 
{
    auto targetIt = phiMap.find(pTarget->Id);
    if (targetIt == phiMap.end() || simBits <= 0 || simBits > 64) return {};
    uint64_t targetPhi = targetIt->second;

    auto countUnresolvedPairs = [&](const std::vector<Abc_Obj_t*>& vCut) -> int {
        int numBuckets = 1 << vCut.size();
        std::array<int, 16> ones{};
        std::array<int, 16> zeros{};
        for (int b = 0; b < simBits; ++b) {
            int bucket = 0;
            for (size_t i = 0; i < vCut.size(); ++i) {
                auto it = phiMap.find(vCut[i]->Id);
                if (it == phiMap.end()) return 999999;
                if ((it->second >> b) & 1ULL) {
                    bucket |= (1 << i);
                }
            }
            if ((targetPhi >> b) & 1ULL) ones[bucket]++;
            else zeros[bucket]++;
        }
        int unresolved = 0;
        for (int k = 0; k < numBuckets; ++k) {
            unresolved += ones[k] * zeros[k];
        }
        return unresolved;
    };

    if (countUnresolvedPairs({}) == 0) {
        return {};
    }

    std::vector<std::pair<int, Abc_Obj_t*>> scoredDivs;
    for (Abc_Obj_t* pDiv : vDivisors) {
        if (!pDiv || pDiv == pTarget || !phiMap.count(pDiv->Id)) continue;
        int rem = countUnresolvedPairs({pDiv});
        scoredDivs.push_back({rem, pDiv});
    }
    std::sort(scoredDivs.begin(), scoredDivs.end(), [](const auto& a, const auto& b) {
        if (a.first != b.first) return a.first < b.first;
        return a.second->Id < b.second->Id;
    });

    int attempts = std::min((int)scoredDivs.size(), maxAttempts);
    for (int t = 0; t < attempts; ++t) {
        std::vector<Abc_Obj_t*> L;
        L.push_back(scoredDivs[t].second);
        int curUnresolved = countUnresolvedPairs(L);
        if (curUnresolved == 0) return L;

        while ((int)L.size() < maxCutSize) {
            Abc_Obj_t* pBestDiv = nullptr;
            int bestUnresolved = curUnresolved;

            for (Abc_Obj_t* pCand : vDivisors) {
                if (!pCand || pCand == pTarget || !phiMap.count(pCand->Id)) continue;
                if (std::find(L.begin(), L.end(), pCand) != L.end()) continue;

                std::vector<Abc_Obj_t*> trialL = L;
                trialL.push_back(pCand);
                int rem = countUnresolvedPairs(trialL);

                if (rem < bestUnresolved) {
                    bestUnresolved = rem;
                    pBestDiv = pCand;
                } else if (rem == bestUnresolved && pBestDiv != nullptr && pCand->Id < pBestDiv->Id) {
                    pBestDiv = pCand;
                }
            }

            if (pBestDiv == nullptr) break;
            L.push_back(pBestDiv);
            curUnresolved = bestUnresolved;
            if (curUnresolved == 0) return L;
        }
    }
    return {};
}

// 依賴割集重合成（含組合迴路防護、Don't Care P-Class 查表、延遲守門員與無損替換）
bool PostMapBufferOptimizer::ResynthesizeWithDependencyCut(
    Abc_Obj_t* pTarget,
    const std::vector<Abc_Obj_t*>& vDivisors,
    const std::unordered_map<int, uint64_t>& phiMap,
    int simBits,
    const std::unordered_map<uint16_t, SubNetEntry>& pClassDb) 
{
    if (!pTarget || !Abc_ObjIsNode(pTarget) || Abc_ObjFanoutNum(pTarget) == 0) return false;

    int mffcArea = ComputeMffcArea(pTarget);
    if (mffcArea <= 2) return false;

    std::vector<Abc_Obj_t*> vCut = FindDependencyCut(pTarget, vDivisors, phiMap, simBits, 4, 8);
    if (vCut.empty() || vCut.size() > 4) return false;

    // 萃取局部 4-input 真值表與 Satisfiability Don't Cares
    uint16_t onSet = 0;
    uint16_t careMask = 0;
    auto targetIt = phiMap.find(pTarget->Id);
    if (targetIt == phiMap.end()) return false;
    uint64_t targetPhi = targetIt->second;

    for (int b = 0; b < simBits; ++b) {
        uint16_t pat = 0;
        for (size_t i = 0; i < vCut.size(); ++i) {
            auto it = phiMap.find(vCut[i]->Id);
            if (it == phiMap.end()) return false;
            if ((it->second >> b) & 1ULL) {
                pat |= (1u << i);
            }
        }
        careMask |= (1u << pat);
        if ((targetPhi >> b) & 1ULL) {
            onSet |= (1u << pat);
        }
    }

    // 枚舉 Don't Cares 尋找最省面積 P-Class 子電路
    PClassMatch bestMatch;
    uint16_t dcMask = (~careMask) & 0xFFFFu;
    uint16_t baseTT = onSet & careMask;
    uint16_t sub = 0;
    do {
        uint16_t candTT = baseTT | sub;
        std::array<int, 4> perm{};
        uint16_t canonTT = ComputePCanonical(candTT, perm);

        auto it = pClassDb.find(canonTT);
        if (it != pClassDb.end() && it->second.area < bestMatch.bestNet.area) {
            bestMatch.found = true;
            bestMatch.canonTruth = canonTT;
            bestMatch.perm = perm;
            bestMatch.bestNet = it->second;
        }
        sub = (sub - dcMask) & dcMask;
    } while (sub != 0);

    if (!bestMatch.found || bestMatch.bestNet.area >= mffcArea || !bestMatch.bestNet.pOutGate) {
        return false;
    }

    // 建構新 Mapped 子網路（先建新閘，確認全域延遲不惡化再轉移扇出）
    int oldGlobalDelay = maxDelay_;
    std::vector<Abc_Obj_t*> vNewNodes;
    std::array<Abc_Obj_t*, 4> sharedInvs = {nullptr, nullptr, nullptr, nullptr};

    Mio_Gate_t* pOutGate = bestMatch.bestNet.pOutGate;
    int outPins = Mio_GateReadPinNum(pOutGate);

    Abc_Obj_t* pNewRoot = Abc_NtkCreateNode(pNtk_);
    Abc_ObjSetData(pNewRoot, pOutGate);
    vNewNodes.push_back(pNewRoot);

    for (int p = 0; p < outPins; ++p) {
        if (bestMatch.bestNet.directVar[p] >= 0) {
            int origVar = bestMatch.perm[bestMatch.bestNet.directVar[p]];
            if (origVar >= (int)vCut.size()) {
                for (Abc_Obj_t* pN : vNewNodes) Abc_NtkDeleteObj(pN);
                return false;
            }
            Abc_ObjAddFanin(pNewRoot, vCut[origVar]);
        } else if (bestMatch.bestNet.inGates[p] != nullptr) {
            int subVar = bestMatch.bestNet.inGateVars[p][0];
            int origVar = bestMatch.perm[subVar];
            if (origVar >= (int)vCut.size()) {
                for (Abc_Obj_t* pN : vNewNodes) Abc_NtkDeleteObj(pN);
                return false;
            }
            // 同一 Cut 輸入的反相器可共用（或免費取用既有 INV）
            if (!sharedInvs[origVar]) {
                Abc_Obj_t* pExistInv = FindExistingInv(vCut[origVar], nullptr);
                if (pExistInv && Abc_ObjIsNode(pExistInv) && (Mio_Gate_t*)pExistInv->pData == pGateInv_) {
                    sharedInvs[origVar] = pExistInv;
                } else {
                    Abc_Obj_t* pInvNode = Abc_NtkCreateNode(pNtk_);
                    Abc_ObjSetData(pInvNode, pGateInv_);
                    Abc_ObjAddFanin(pInvNode, vCut[origVar]);
                    sharedInvs[origVar] = pInvNode;
                    vNewNodes.push_back(pInvNode);
                }
            }
            Abc_ObjAddFanin(pNewRoot, sharedInvs[origVar]);
        }
    }

    // 暫存並轉移 pTarget 的所有扇出至 pNewRoot
    struct EdgeBackup { Abc_Obj_t* pConsumer; std::vector<Abc_Obj_t*> vOrigFanins; };
    std::vector<EdgeBackup> vBackups;
    std::vector<Abc_Obj_t*> vConsumers;
    Abc_Obj_t* pFo;
    int k;
    Abc_ObjForEachFanout(pTarget, pFo, k) {
        if (std::find(vConsumers.begin(), vConsumers.end(), pFo) == vConsumers.end()) {
            vConsumers.push_back(pFo);
        }
    }

    for (Abc_Obj_t* pCons : vConsumers) {
        std::vector<Abc_Obj_t*> origPins;
        Abc_Obj_t* pIn;
        int p;
        Abc_ObjForEachFanin(pCons, pIn, p) origPins.push_back(pIn);
        vBackups.push_back({pCons, origPins});

        Abc_ObjRemoveFanins(pCons);
        for (Abc_Obj_t* pOrig : origPins) {
            Abc_ObjAddFanin(pCons, (pOrig == pTarget) ? pNewRoot : pOrig);
        }
    }

    // 延遲守門員：若替換後推高全圖關鍵延遲，立即回滾
    // 將新節點、下游消費者、以及所有被新增扇出負載的 vCut 葉節點全部納入 STA 重算種子！
    std::vector<Abc_Obj_t*> vSeeds = vNewNodes;
    vSeeds.insert(vSeeds.end(), vConsumers.begin(), vConsumers.end());
    for (Abc_Obj_t* pLeaf : vCut) {
        if (Abc_ObjIsNode(pLeaf)) {
            vSeeds.push_back(pLeaf);
        }
    }
    int localWorstAT = 0;
    int newGlobalDelay = EvaluateModifiedDelay(vSeeds, localWorstAT);

    if (newGlobalDelay > oldGlobalDelay) {
        for (auto& bk : vBackups) {
            Abc_ObjRemoveFanins(bk.pConsumer);
            for (Abc_Obj_t* pOrig : bk.vOrigFanins) Abc_ObjAddFanin(bk.pConsumer, pOrig);
        }
        for (int i = (int)vNewNodes.size() - 1; i >= 0; --i) {
            Abc_NtkDeleteObj(vNewNodes[i]);
        }
        return false;
    }

    maxDelay_ = newGlobalDelay;
    return true;
}

// ============================================================================
// 嚴格真值表驗證（支援腳位重排 perm）：
// 驗證 pOrig(x_0, ..., x_{n-1}) == !pDual(!x_{perm[0]}, ..., !x_{perm[n-1]})
// 確保任何非對稱複合閘（AOI/OAI）在轉換與腳位重排後，布林函數 100% 數學等價
// ============================================================================
static bool VerifyDualTruthWithPerm(Mio_Gate_t* pOrig, Mio_Gate_t* pDual, const std::vector<int>& perm) {
    if (!pOrig || !pDual) return false;
    int nPins = Mio_GateReadPinNum(pOrig);
    if (nPins != Mio_GateReadPinNum(pDual) || nPins <= 0 || nPins > 6) return false;
    if ((int)perm.size() != nPins) return false;

    word uOrig = Mio_GateReadTruth(pOrig);
    word uDual = Mio_GateReadTruth(pDual);

    int nMinterms = 1 << nPins;
    for (int m = 0; m < nMinterms; ++m) {
        int origOut = (uOrig >> m) & 1;

        // 構造對偶閘的反向重排輸入 minterm
        int dualM = 0;
        for (int p = 0; p < nPins; ++p) {
            int origBit = (m >> perm[p]) & 1;
            int invBit = origBit ^ 1;
            dualM |= (invBit << p);
        }
        int dualOut = (uDual >> dualM) & 1;

        if (origOut == dualOut) return false;
    }
    return true;
}

// 保留原有介面的標準恆等腳位對偶驗證
static bool VerifyStrictDualTruth(Mio_Gate_t* pOrig, Mio_Gate_t* pDual) {
    if (!pOrig || !pDual) return false;
    int nPins = Mio_GateReadPinNum(pOrig);
    std::vector<int> idPerm(nPins);
    std::iota(idPerm.begin(), idPerm.end(), 0);
    return VerifyDualTruthWithPerm(pOrig, pDual, idPerm);
}

// ============================================================================
// 全面查詢 iwls27.genlib 所有合法對偶閘配對（含 BUF <-> INV 及全部 13 組反相閘）
// ============================================================================
Mio_Gate_t* PostMapBufferOptimizer::GetDualGate(Mio_Gate_t* pGate) const {
    if (!pGate || !pLib_) return nullptr;
    const char* pName = Mio_GateReadName(pGate);
    if (!pName) return nullptr;

    std::string name(pName);
    std::string dualName;
    if (name == "BUF") {
        dualName = "INV";
    } else if (name == "INV") {
        dualName = "BUF";
    } else if (name.rfind("AOI", 0) == 0) {
        dualName = "OAI" + name.substr(3);
    } else if (name.rfind("OAI", 0) == 0) {
        dualName = "AOI" + name.substr(3);
    } else if (name.rfind("NAND", 0) == 0) {
        dualName = "NOR" + name.substr(4);
    } else if (name.rfind("NOR", 0) == 0) {
        dualName = "NAND" + name.substr(4);
    } else {
        return nullptr;
    }

    Mio_Gate_t* pDual = Mio_LibraryReadGateByName(pLib_, const_cast<char*>(dualName.c_str()), nullptr);
    if (!VerifyStrictDualTruth(pGate, pDual)) {
        return nullptr;
    }
    return pDual;
}

// ============================================================================
// 雙向尋找訊號源 pSrc 的「反相節點 (~pSrc)」：
// 1. 【向上溯源】若 pSrc 本身就是一顆 INV，其輸入 Abc_ObjFanin0(pSrc) 就是現成的 ~pSrc（零額外負載！）
// 2. 【向下搜尋】在 pSrc 的現有扇出中尋找扇出未滿的 INV 閘
// ============================================================================
Abc_Obj_t* PostMapBufferOptimizer::FindExistingInv(Abc_Obj_t* pSrc, Abc_Obj_t* pExclude) const {
    if (!pSrc || !pGateInv_) return nullptr;

    // 優化 1：若輸入來源本身已經是 INV 閘，直接取其輸入端（負負得正，免增加任何 INV 負載）
    if (Abc_ObjIsNode(pSrc) && (Mio_Gate_t*)pSrc->pData == pGateInv_) {
        Abc_Obj_t* pOrigDriver = Abc_ObjFanin0(pSrc);
        // 若原驅動是 PI/常數（無扇出懲罰）或非關鍵低負載節點，可直接共用
        if (!Abc_ObjIsNode(pOrigDriver)) {
            return pOrigDriver;
        }
        int drvFanout = Abc_ObjFanoutNum(pOrigDriver);
        int drvSlack = (pOrigDriver->Id < (int)vSlack_.size()) ? vSlack_[pOrigDriver->Id] : 0;
        if (drvFanout < cfg_.branchFactor && drvSlack > 1) {
            return pOrigDriver;
        }
    }

    // 優化 2：向下尋找現有的 INV 節點
    Abc_Obj_t* pFo;
    int k;
    Abc_ObjForEachFanout(pSrc, pFo, k) {
        if (pFo == pExclude) continue;
        if (Abc_ObjIsNode(pFo) && (Mio_Gate_t*)pFo->pData == pGateInv_) {
            int foSlack = (pFo->Id < (int)vSlack_.size()) ? vSlack_[pFo->Id] : 0;
            // 保護關鍵路徑上的 INV 不因借線而超過分支度上限
            int maxAllowed = (foSlack <= 1) ? 2 : cfg_.branchFactor;
            if (Abc_ObjFanoutNum(pFo) > 0 && Abc_ObjFanoutNum(pFo) < maxAllowed) {
                return pFo;
            }
        }
    }
    return nullptr;
}

void PostMapBufferOptimizer::ComputeMappedSTA() {
    int nObjs = Abc_NtkObjNumMax(pNtk_);
    vAT_.assign(nObjs, 0);
    vRT_.assign(nObjs, 999999);
    vSlack_.assign(nObjs, 0);
    maxDelay_ = 0;

    Vec_Ptr_t* vNodes = Abc_NtkDfs(pNtk_, 0);
    if (!vNodes) return;

    Abc_Obj_t* pObj;
    int i;
    Vec_PtrForEachEntry(Abc_Obj_t*, vNodes, pObj, i) {
        if (!Abc_ObjIsNode(pObj)) continue;
        if (Abc_ObjFanoutNum(pObj) == 0) continue;
        Mio_Gate_t* pGate = (Mio_Gate_t*)pObj->pData;
        int D = GetGateIntrinsicDelay(pGate);
        int F = Abc_ObjFanoutNum(pObj);
        if (D == 0) {
            vAT_[pObj->Id] = 0;
            continue;
        }

        int maxInAT = 0;
        Abc_Obj_t* pFanin;
        int k;
        Abc_ObjForEachFanin(pObj, pFanin, k) {
            maxInAT = std::max(maxInAT, vAT_[pFanin->Id]);
        }

        int outAT = maxInAT + D + std::max(0, F - 1);
        vAT_[pObj->Id] = outAT;
        maxDelay_ = std::max(maxDelay_, outAT);
    }

    Abc_NtkForEachPo(pNtk_, pObj, i) {
        Abc_Obj_t* pDriver = Abc_ObjFanin0(pObj);
        vAT_[pObj->Id] = vAT_[pDriver->Id];
        maxDelay_ = std::max(maxDelay_, vAT_[pObj->Id]);
    }

    Abc_NtkForEachPo(pNtk_, pObj, i) {
        vRT_[pObj->Id] = maxDelay_;
        Abc_Obj_t* pDriver = Abc_ObjFanin0(pObj);
        vRT_[pDriver->Id] = std::min(vRT_[pDriver->Id], maxDelay_);
    }

    for (i = Vec_PtrSize(vNodes) - 1; i >= 0; --i) {
        pObj = (Abc_Obj_t*)Vec_PtrEntry(vNodes, i);
        if (!Abc_ObjIsNode(pObj)) continue;
        if (Abc_ObjFanoutNum(pObj) == 0) continue;
        Mio_Gate_t* pGate = (Mio_Gate_t*)pObj->pData;
        int D = GetGateIntrinsicDelay(pGate);
        int F = Abc_ObjFanoutNum(pObj);
        if (D == 0) continue;

        int gateDelay = D + std::max(0, F - 1);
        int reqBeforeGate = vRT_[pObj->Id] - gateDelay;

        Abc_Obj_t* pFanin;
        int k;
        Abc_ObjForEachFanin(pObj, pFanin, k) {
            vRT_[pFanin->Id] = std::min(vRT_[pFanin->Id], reqBeforeGate);
        }
    }

    Vec_PtrForEachEntry(Abc_Obj_t*, vNodes, pObj, i) {
        vSlack_[pObj->Id] = vRT_[pObj->Id] - vAT_[pObj->Id];
    }
    Vec_PtrFree(vNodes);
}

int PostMapBufferOptimizer::EvaluateModifiedDelay(const std::vector<Abc_Obj_t*>& vSeeds, int& outLocalWorstAT) const {
    std::unordered_map<int, int> tempAT;
    outLocalWorstAT = 0;

    auto getAT = [&](Abc_Obj_t* pObj) -> int {
        if (!pObj || !Abc_ObjIsNode(pObj)) return 0;
        auto it = tempAT.find(pObj->Id);
        if (it != tempAT.end()) return it->second;
        if (pObj->Id < (int)vAT_.size()) return vAT_[pObj->Id];
        return 0;
    };

    std::unordered_set<int> visited;
    std::vector<Abc_Obj_t*> postOrder;

    auto dfsTfo = [&](auto& self, Abc_Obj_t* pCur) -> void {
        if (!pCur || !Abc_ObjIsNode(pCur)) return;
        if (visited.count(pCur->Id)) return;
        visited.insert(pCur->Id);

        Abc_Obj_t* pFo;
        int k;
        Abc_ObjForEachFanout(pCur, pFo, k) {
            if (Abc_ObjIsNode(pFo)) {
                self(self, pFo);
            }
        }
        postOrder.push_back(pCur);
    };

    for (Abc_Obj_t* pSeed : vSeeds) {
        dfsTfo(dfsTfo, pSeed);
    }

    for (int i = (int)postOrder.size() - 1; i >= 0; --i) {
        Abc_Obj_t* pCur = postOrder[i];
        int F = Abc_ObjFanoutNum(pCur);
        if (F == 0) continue;

        Mio_Gate_t* pGate = (Mio_Gate_t*)pCur->pData;
        int D = GetGateIntrinsicDelay(pGate);
        if (D == 0) {
            tempAT[pCur->Id] = 0;
            continue;
        }

        int maxInAT = 0;
        Abc_Obj_t* pFanin;
        int k;
        Abc_ObjForEachFanin(pCur, pFanin, k) {
            maxInAT = std::max(maxInAT, getAT(pFanin));
        }

        int newAT = maxInAT + D + std::max(0, F - 1);
        tempAT[pCur->Id] = newAT;
        outLocalWorstAT = std::max(outLocalWorstAT, newAT);
    }

    int trueMaxDelay = 0;
    Abc_Obj_t* pPo;
    int i;
    Abc_NtkForEachPo(pNtk_, pPo, i) {
        Abc_Obj_t* pDriver = Abc_ObjFanin0(pPo);
        trueMaxDelay = std::max(trueMaxDelay, getAT(pDriver));
    }
    return trueMaxDelay;
}

int PostMapBufferOptimizer::SweepDanglingGates() {
    int removedTotal = 0;
    while (true) {
        std::vector<Abc_Obj_t*> vDead;
        Abc_Obj_t* pObj;
        int i;
        Abc_NtkForEachNode(pNtk_, pObj, i) {
            if (Abc_ObjFanoutNum(pObj) == 0) {
                vDead.push_back(pObj);
            }
        }
        if (vDead.empty()) break;
        for (Abc_Obj_t* pDead : vDead) {
            Abc_NtkDeleteObj(pDead);
            removedTotal++;
        }
    }
    return removedTotal;
}

// ============================================================================
// 尋找可吸收 ~pDriver 的最佳對偶匹配（含腳位重排與雙極性 AOI22/OAI22 支援）
// ============================================================================
struct DualMatchResult {
    bool matched = false;
    Mio_Gate_t* pDualGate = nullptr;
    Abc_Obj_t* pOutInv = nullptr;        // 若非 nullptr 代表輸出端有現成 INV 可直接消除
    bool isBinateSwapOnly = false;       // 若為 true 代表是 AOI22/OAI22 雙極性內部對調（不換閘型、不需補輸出 INV）
    std::vector<Abc_Obj_t*> vFinalPinDrivers; // 最終各腳位的新驅動（nullptr 代表由新 Root INV ~S 驅動）
};

static DualMatchResult FindBestDualMatch(
    Abc_Obj_t* pFanout,
    Abc_Obj_t* pDriver,
    Mio_Gate_t* pGateInv,
    Mio_Gate_t* pDualGate,
    int slack,
    const std::function<Abc_Obj_t*(Abc_Obj_t*, Abc_Obj_t*)>& findInvFn)
{
    DualMatchResult res;
    if (!pFanout || !Abc_ObjIsNode(pFanout)) return res;

    Mio_Gate_t* pOrigGate = (Mio_Gate_t*)pFanout->pData;
    int nPins = Abc_ObjFaninNum(pFanout);

    // ------------------------------------------------------------------------
    // 特殊模式 A：雙極性 MUXI / XOR2 結構吸收（AOI22 / OAI22 同時吃 S 與 ~S）
    // 例如：AOI22(S, a, ~S, b) == !(S*a + ~S*b) == !(!S*b + S*a) == AOI22(~S, b, S, a)
    // 當 pDriver 同時驅動 pFanout 的正腳位，且 pDriver 的某顆 INV 也驅動 pFanout 另一腳位時，
    // 直接讓正腳位改吃第一層 Root INV (~S)，並將原本接 ~S 的腳位直接拉回 pDriver (S)！
    // 效果：不用換閘型、不用補輸出 INV、不需其他腳位有反相器，零成本直接吸收 ~S！
    // ------------------------------------------------------------------------
    const char* pGateName = Mio_GateReadName(pOrigGate);
    if (pGateName && (strcmp(pGateName, "AOI22") == 0 || strcmp(pGateName, "OAI22") == 0) && nPins == 4) {
        Abc_Obj_t* f0 = Abc_ObjFanin(pFanout, 0);
        Abc_Obj_t* f1 = Abc_ObjFanin(pFanout, 1);
        Abc_Obj_t* f2 = Abc_ObjFanin(pFanout, 2);
        Abc_Obj_t* f3 = Abc_ObjFanin(pFanout, 3);

        auto isInvOf = [&](Abc_Obj_t* pNode, Abc_Obj_t* pSrc) -> bool {
            return Abc_ObjIsNode(pNode) && (Mio_Gate_t*)pNode->pData == pGateInv && Abc_ObjFanin0(pNode) == pSrc;
        };

        // 檢查第一組 (f0, f1) 與第二組 (f2, f3) 是否為 (S, a) 與 (~S, b) 的互補對
        if (f0 == pDriver && isInvOf(f2, pDriver)) {
            res.matched = true;
            res.isBinateSwapOnly = true;
            res.pDualGate = pOrigGate;
            res.vFinalPinDrivers = { nullptr, f3, pDriver, f1 }; // (~S, b, S, a)
            return res;
        }
        if (f2 == pDriver && isInvOf(f0, pDriver)) {
            res.matched = true;
            res.isBinateSwapOnly = true;
            res.pDualGate = pOrigGate;
            res.vFinalPinDrivers = { pDriver, f3, nullptr, f1 }; // (S, b, ~S, a)
            return res;
        }
        if (f1 == pDriver && isInvOf(f3, pDriver)) {
            res.matched = true;
            res.isBinateSwapOnly = true;
            res.pDualGate = pOrigGate;
            res.vFinalPinDrivers = { f2, nullptr, f0, pDriver }; // (b, ~S, a, S)
            return res;
        }
        if (f3 == pDriver && isInvOf(f1, pDriver)) {
            res.matched = true;
            res.isBinateSwapOnly = true;
            res.pDualGate = pOrigGate;
            res.vFinalPinDrivers = { f2, pDriver, f0, nullptr }; // (b, S, a, ~S)
            return res;
        }
    }

    // ------------------------------------------------------------------------
    // 一般模式 B：全閘德摩根對偶轉換（NAND<->NOR, AOI<->OAI, BUF->INV）
    // ------------------------------------------------------------------------
    if (!pDualGate) return res;

    // 檢查輸出端是否剛好有一顆可消除的 INV
    Abc_Obj_t* pExistingOutInv = nullptr;
    if (Abc_ObjFanoutNum(pFanout) == 1) {
        Abc_Obj_t* pNextGate = Abc_ObjFanout0(pFanout);
        if (Abc_ObjIsNode(pNextGate) && (Mio_Gate_t*)pNextGate->pData == pGateInv) {
            pExistingOutInv = pNextGate;
        }
    }

    // 觸發門檻：
    // 1. 輸出原本就有 INV（轉換後直接消滅輸出 INV，淨賺面積與延遲，任何 Slack 都做！）
    // 2. 該閘位於關鍵路徑 (slack <= 0) 且扇出 >= 2（補輸出 INV 可順便分流該關鍵閘的重負載）
    if (pExistingOutInv == nullptr && !(slack <= 0 && Abc_ObjFanoutNum(pFanout) >= 2)) {
        return res;
    }

    // 為每個原始腳位尋找反相驅動
    std::vector<Abc_Obj_t*> vInvDrivers(nPins, nullptr);
    for (int p = 0; p < nPins; ++p) {
        Abc_Obj_t* pIn = Abc_ObjFanin(pFanout, p);
        if (pIn == pDriver) {
            vInvDrivers[p] = nullptr; // 由新 Root INV (~S) 驅動
        } else {
            Abc_Obj_t* pAvailInv = findInvFn(pIn, pFanout);
            if (!pAvailInv) return res; // 只要有任何一腳無法免費取得反相訊號就放棄
            vInvDrivers[p] = pAvailInv;
        }
    }

    // 枚舉腳位排列（預設先測恆等排列，若失敗則在 <=4 輸入時搜索所有合法真值表對偶排列）
    std::vector<int> perm(nPins);
    std::iota(perm.begin(), perm.end(), 0);

    if (VerifyDualTruthWithPerm(pOrigGate, pDualGate, perm)) {
        res.matched = true;
        res.pDualGate = pDualGate;
        res.pOutInv = pExistingOutInv;
        res.vFinalPinDrivers = std::move(vInvDrivers);
        return res;
    }

    if (nPins <= 4) {
        while (std::next_permutation(perm.begin(), perm.end())) {
            if (VerifyDualTruthWithPerm(pOrigGate, pDualGate, perm)) {
                res.matched = true;
                res.pDualGate = pDualGate;
                res.pOutInv = pExistingOutInv;
                res.vFinalPinDrivers.resize(nPins);
                for (int p = 0; p < nPins; ++p) {
                    res.vFinalPinDrivers[p] = vInvDrivers[perm[p]];
                }
                return res;
            }
        }
    }

    return res;
}

bool PostMapBufferOptimizer::BufferAndAbsorbNode(Abc_Obj_t* pDriver) {
    int totalFanouts = Abc_ObjFanoutNum(pDriver);
    if (totalFanouts < cfg_.fanoutThreshold) return false;

    int oldGlobalDelay = maxDelay_;
    int oldDriverAT = (pDriver->Id < (int)vAT_.size()) ? vAT_[pDriver->Id] : 0;

    struct ConsumerBackup {
        Abc_Obj_t* pConsumer;
        std::vector<Abc_Obj_t*> vOrigFanins;
    };
    struct GateBackup {
        Abc_Obj_t* pNode;
        Mio_Gate_t* pOldGate;
    };
    std::vector<ConsumerBackup> vConsumerBackups;
    std::unordered_set<int> backedUpConsumers;
    std::vector<GateBackup> vGateBackups;
    std::vector<Abc_Obj_t*> vCreatedInvs;
    std::vector<Abc_Obj_t*> vModifiedSeeds = { pDriver };

    auto backupConsumer = [&](Abc_Obj_t* pConsumer) {
        if (backedUpConsumers.count(pConsumer->Id)) return;
        backedUpConsumers.insert(pConsumer->Id);
        std::vector<Abc_Obj_t*> orig;
        Abc_Obj_t* pIn;
        int p;
        Abc_ObjForEachFanin(pConsumer, pIn, p) {
            orig.push_back(pIn);
        }
        vConsumerBackups.push_back({pConsumer, std::move(orig)});
    };

    auto safePatchAllPins = [&](Abc_Obj_t* pConsumer, const std::vector<Abc_Obj_t*>& vNewFanins) {
        backupConsumer(pConsumer);
        Abc_ObjRemoveFanins(pConsumer);
        for (Abc_Obj_t* pIn : vNewFanins) {
            Abc_ObjAddFanin(pConsumer, pIn);
        }
    };

    auto safePatchSinglePin = [&](Abc_Obj_t* pConsumer, int targetPin, Abc_Obj_t* pNewDrv) {
        backupConsumer(pConsumer);
        int nPins = Abc_ObjFaninNum(pConsumer);
        std::vector<Abc_Obj_t*> vNewFanins(nPins);
        for (int p = 0; p < nPins; ++p) {
            vNewFanins[p] = (p == targetPin) ? pNewDrv : Abc_ObjFanin(pConsumer, p);
        }
        Abc_ObjRemoveFanins(pConsumer);
        for (int p = 0; p < nPins; ++p) {
            Abc_ObjAddFanin(pConsumer, vNewFanins[p]);
        }
    };

    auto rollbackChanges = [&]() {
        for (int i = (int)vConsumerBackups.size() - 1; i >= 0; --i) {
            Abc_Obj_t* pCons = vConsumerBackups[i].pConsumer;
            Abc_ObjRemoveFanins(pCons);
            for (Abc_Obj_t* pOrigIn : vConsumerBackups[i].vOrigFanins) {
                Abc_ObjAddFanin(pCons, pOrigIn);
            }
        }
        for (int i = (int)vGateBackups.size() - 1; i >= 0; --i) {
            Abc_ObjSetData(vGateBackups[i].pNode, vGateBackups[i].pOldGate);
        }
        for (int i = (int)vCreatedInvs.size() - 1; i >= 0; --i) {
            Abc_NtkDeleteObj(vCreatedInvs[i]);
        }
    };

    struct DualCandidate {
        Abc_Obj_t* pObj;
        int reqTime;
        DualMatchResult matchInfo;
    };
    struct TargetItem {
        Abc_Obj_t* pObj;
        int reqTime;
        int slack;
        int pinLoad;
    };

    std::vector<TargetItem> vPosTargets;
    std::vector<TargetItem> vInvTargets;
    std::vector<TargetItem> vBufTargets; // 新增：下游為 BUF 閘（可直接跨過或轉成 INV）
    std::vector<DualCandidate> vDualTargets;

    auto findInvWrapper = [&](Abc_Obj_t* pSrc, Abc_Obj_t* pExcl) -> Abc_Obj_t* {
        return FindExistingInv(pSrc, pExcl);
    };

    std::unordered_set<int> seenFanouts;
    Abc_Obj_t* pFanout;
    int k;
    Abc_ObjForEachFanout(pDriver, pFanout, k) {
        if (seenFanouts.count(pFanout->Id)) continue;
        seenFanouts.insert(pFanout->Id);

        int pinLoad = 0;
        if (Abc_ObjIsPo(pFanout)) {
            pinLoad = 1;
        } else {
            Abc_Obj_t* pIn;
            int p;
            Abc_ObjForEachFanin(pFanout, pIn, p) {
                if (pIn == pDriver) pinLoad++;
            }
        }

        int rt = (pFanout->Id < (int)vRT_.size()) ? vRT_[pFanout->Id] : 999999;
        int slk = (pFanout->Id < (int)vSlack_.size()) ? vSlack_[pFanout->Id] : 999999;
        if (Abc_ObjIsNode(pFanout)) {
            Mio_Gate_t* pG = (Mio_Gate_t*)pFanout->pData;
            int D = GetGateIntrinsicDelay(pG);
            int F = Abc_ObjFanoutNum(pFanout);
            rt -= (D + std::max(0, F - 1));
        }

        if (Abc_ObjIsNode(pFanout)) {
            Mio_Gate_t* pOrigGate = (Mio_Gate_t*)pFanout->pData;
            const char* pGName = Mio_GateReadName(pOrigGate);

            // 1. 下游本身為 INV
            if (pOrigGate == pGateInv_) {
                vInvTargets.push_back({pFanout, rt, slk, pinLoad});
                continue;
            }

            // 2. 下游本身為 BUF（Area=4, D=2）：可直接跨過並交由 Leaf INV 驅動，省去 BUF！
            if (pGName && strcmp(pGName, "BUF") == 0) {
                vBufTargets.push_back({pFanout, rt, slk, pinLoad});
                continue;
            }

            // 3. 檢測廣義德摩根對偶配對與雙極性 AOI22/OAI22 吸收
            Mio_Gate_t* pDualGate = GetDualGate(pOrigGate);
            DualMatchResult match = FindBestDualMatch(pFanout, pDriver, pGateInv_, pDualGate, slk, findInvWrapper);
            if (match.matched) {
                vDualTargets.push_back({pFanout, rt, std::move(match)});
                continue;
            }
        }

        vPosTargets.push_back({pFanout, rt, slk, pinLoad});
    }

    int totalUnique = (int)vPosTargets.size() + (int)vInvTargets.size() +
                      (int)vBufTargets.size() + (int)vDualTargets.size();
    if (totalUnique <= 2) return false;

    auto cmpTarget = [](const TargetItem& a, const TargetItem& b) { return a.reqTime < b.reqTime; };
    auto cmpDual   = [](const DualCandidate& a, const DualCandidate& b) { return a.reqTime < b.reqTime; };
    std::sort(vPosTargets.begin(), vPosTargets.end(), cmpTarget);
    std::sort(vInvTargets.begin(), vInvTargets.end(), cmpTarget);
    std::sort(vBufTargets.begin(), vBufTargets.end(), cmpTarget);
    std::sort(vDualTargets.begin(), vDualTargets.end(), cmpDual);

    int b = cfg_.branchFactor;
    int keepPosDirect = vPosTargets.empty() ? 0 : 1;
    int offloadPosCount = (int)vPosTargets.size() - keepPosDirect;

    // 統計被吸收的 BUF 後級正極性負載數（將直接併入第二層 Leaf INV 驅動）
    int absorbedBufOutLoads = 0;
    for (const auto& bufItem : vBufTargets) {
        std::unordered_set<int> uniqBufFo;
        Abc_Obj_t* pFo;
        int m;
        Abc_ObjForEachFanout(bufItem.pObj, pFo, m) {
            if (!uniqBufFo.count(pFo->Id)) {
                uniqBufFo.insert(pFo->Id);
                absorbedBufOutLoads++;
            }
        }
    }

    int critOffloadCount = 0;
    for (int idx = keepPosDirect; idx < (int)vPosTargets.size(); ++idx) {
        if (vPosTargets[idx].slack <= 1) critOffloadCount++;
    }
    int nonCritOffloadCount = (offloadPosCount - critOffloadCount) + absorbedBufOutLoads;
    int critLeafInvs = (critOffloadCount + 1) / 2;
    int nonCritLeafInvs = (nonCritOffloadCount + b - 1) / b;
    int numLeafInvs = critLeafInvs + nonCritLeafInvs;

    int totalNegLoads = numLeafInvs;
    for (const auto& invItem : vInvTargets) {
        Abc_Obj_t* pOldInv = invItem.pObj;
        std::unordered_set<int> uniqGC;
        Abc_Obj_t* pGC;
        int m;
        Abc_ObjForEachFanout(pOldInv, pGC, m) {
            if (!uniqGC.count(pGC->Id)) {
                uniqGC.insert(pGC->Id);
                totalNegLoads++;
            }
        }
    }
    for (const auto& dualItem : vDualTargets) {
        for (Abc_Obj_t* pDrv : dualItem.matchInfo.vFinalPinDrivers) {
            if (pDrv == nullptr) totalNegLoads++;
        }
    }

    int numRootInvs = (totalNegLoads + b - 1) / b;
    int newDriverFanout = keepPosDirect + numRootInvs;
    if (newDriverFanout >= totalFanouts - 1) {
        return false;
    }

    // 建立第一層 Root INV (~S)
    std::vector<Abc_Obj_t*> vRootInvs;
    for (int r = 0; r < numRootInvs; ++r) {
        Abc_Obj_t* pRoot = Abc_NtkCreateNode(pNtk_);
        Abc_ObjSetData(pRoot, pGateInv_);
        Abc_ObjAddFanin(pRoot, pDriver);
        vRootInvs.push_back(pRoot);
        vCreatedInvs.push_back(pRoot);
        vModifiedSeeds.push_back(pRoot);
    }

    int rootPinCursor = 0;

    // 5A. 跨過下游 INV（單級極性吸收 I）
    for (const auto& invItem : vInvTargets) {
        Abc_Obj_t* pOldInv = invItem.pObj;
        vModifiedSeeds.push_back(pOldInv);

        std::vector<Abc_Obj_t*> vUniqueGCs;
        Abc_Obj_t* pGC;
        int m;
        Abc_ObjForEachFanout(pOldInv, pGC, m) {
            if (std::find(vUniqueGCs.begin(), vUniqueGCs.end(), pGC) == vUniqueGCs.end()) {
                vUniqueGCs.push_back(pGC);
            }
        }
        for (Abc_Obj_t* pGC : vUniqueGCs) {
            Abc_Obj_t* pAssignedRoot = vRootInvs[rootPinCursor / b];
            rootPinCursor++;

            int nPins = Abc_ObjFaninNum(pGC);
            for (int p = 0; p < nPins; ++p) {
                if (Abc_ObjFanin(pGC, p) == pOldInv) {
                    safePatchSinglePin(pGC, p, pAssignedRoot);
                }
            }
        }
    }

    // 5B. 全面對偶閘與雙極性 AOI22/OAI22 極性吸收（單級極性吸收 II）
    for (const auto& dualItem : vDualTargets) {
        Abc_Obj_t* pTargetGate = dualItem.pObj;
        const auto& info = dualItem.matchInfo;
        vModifiedSeeds.push_back(pTargetGate);

        if (!info.isBinateSwapOnly) {
            vGateBackups.push_back({pTargetGate, (Mio_Gate_t*)pTargetGate->pData});
            Abc_ObjSetData(pTargetGate, info.pDualGate);
        }

        int nPins = Abc_ObjFaninNum(pTargetGate);
        std::vector<Abc_Obj_t*> vFinalPins(nPins);
        for (int p = 0; p < nPins; ++p) {
            Abc_Obj_t* pNewPinDrv = info.vFinalPinDrivers[p];
            if (pNewPinDrv == nullptr) {
                pNewPinDrv = vRootInvs[rootPinCursor / b];
                rootPinCursor++;
            }
            vFinalPins[p] = pNewPinDrv;
            vModifiedSeeds.push_back(pNewPinDrv);
        }
        safePatchAllPins(pTargetGate, vFinalPins);

        // 若為雙極性原地交換（AOI22/OAI22），輸出極性不變，無需更動輸出端！
        if (info.isBinateSwapOnly) {
            continue;
        }

        if (info.pOutInv != nullptr) {
            // 情況 1：消除原輸出端 INV
            Abc_Obj_t* pOutInv = info.pOutInv;
            vModifiedSeeds.push_back(pOutInv);
            std::vector<Abc_Obj_t*> vOutConsumers;
            Abc_Obj_t* pCons;
            int m;
            Abc_ObjForEachFanout(pOutInv, pCons, m) {
                if (std::find(vOutConsumers.begin(), vOutConsumers.end(), pCons) == vOutConsumers.end()) {
                    vOutConsumers.push_back(pCons);
                }
            }
            for (Abc_Obj_t* pCons : vOutConsumers) {
                int cPins = Abc_ObjFaninNum(pCons);
                for (int p = 0; p < cPins; ++p) {
                    if (Abc_ObjFanin(pCons, p) == pOutInv) {
                        safePatchSinglePin(pCons, p, pTargetGate);
                    }
                }
            }
        } else {
            // 情況 2：補一顆輸出補償 INV 並分流高扇出負載
            std::vector<Abc_Obj_t*> vOutConsumers;
            Abc_Obj_t* pCons;
            int m;
            Abc_ObjForEachFanout(pTargetGate, pCons, m) {
                if (std::find(vOutConsumers.begin(), vOutConsumers.end(), pCons) == vOutConsumers.end()) {
                    vOutConsumers.push_back(pCons);
                }
            }
            Abc_Obj_t* pCompInv = Abc_NtkCreateNode(pNtk_);
            Abc_ObjSetData(pCompInv, pGateInv_);
            Abc_ObjAddFanin(pCompInv, pTargetGate);
            vCreatedInvs.push_back(pCompInv);
            vModifiedSeeds.push_back(pCompInv);

            for (Abc_Obj_t* pCons : vOutConsumers) {
                int cPins = Abc_ObjFaninNum(pCons);
                for (int p = 0; p < cPins; ++p) {
                    if (Abc_ObjFanin(pCons, p) == pTargetGate) {
                        safePatchSinglePin(pCons, p, pCompInv);
                    }
                }
            }
        }
    }

    // 5C. 建立第二層 Leaf INV (S)
    std::vector<Abc_Obj_t*> vLeafInvs;
    for (int l = 0; l < numLeafInvs; ++l) {
        Abc_Obj_t* pAssignedRoot = vRootInvs[rootPinCursor / b];
        rootPinCursor++;

        Abc_Obj_t* pLeaf = Abc_NtkCreateNode(pNtk_);
        Abc_ObjSetData(pLeaf, pGateInv_);
        Abc_ObjAddFanin(pLeaf, pAssignedRoot);
        vLeafInvs.push_back(pLeaf);
        vCreatedInvs.push_back(pLeaf);
        vModifiedSeeds.push_back(pLeaf);
    }

    // 5D. 分配正極性下游負載與被吸收的 BUF 後級負載至第二層 Leaf INV
    int leafIdx = 0;
    int currentLeafLoad = 0;
    auto assignToLeaf = [&](Abc_Obj_t* pTargetObj, Abc_Obj_t* pOldSrc) {
        int cap = (leafIdx < critLeafInvs) ? 2 : b;
        if (currentLeafLoad >= cap && leafIdx + 1 < numLeafInvs) {
            leafIdx++;
            currentLeafLoad = 0;
        }
        Abc_Obj_t* pAssignedLeaf = vLeafInvs[leafIdx];
        currentLeafLoad++;
        vModifiedSeeds.push_back(pTargetObj);

        int nPins = Abc_ObjFaninNum(pTargetObj);
        for (int p = 0; p < nPins; ++p) {
            if (Abc_ObjFanin(pTargetObj, p) == pOldSrc) {
                safePatchSinglePin(pTargetObj, p, pAssignedLeaf);
            }
        }
    };

    for (int idx = keepPosDirect; idx < (int)vPosTargets.size(); ++idx) {
        assignToLeaf(vPosTargets[idx].pObj, pDriver);
    }

    // 跨過下游原有的 BUF，直接將其後級改接至 Leaf INV（原生 BUF 變為懸空並回收，淨省 4 面積 + 2 延遲）
    for (const auto& bufItem : vBufTargets) {
        Abc_Obj_t* pOldBuf = bufItem.pObj;
        vModifiedSeeds.push_back(pOldBuf);
        std::vector<Abc_Obj_t*> vBufConsumers;
        Abc_Obj_t* pCons;
        int m;
        Abc_ObjForEachFanout(pOldBuf, pCons, m) {
            if (std::find(vBufConsumers.begin(), vBufConsumers.end(), pCons) == vBufConsumers.end()) {
                vBufConsumers.push_back(pCons);
            }
        }
        for (Abc_Obj_t* pCons : vBufConsumers) {
            assignToLeaf(pCons, pOldBuf);
        }
    }

    // 6. 延遲感知 Commit / Rollback 守門員
    int localWorstAT = 0;
    int newGlobalDelay = EvaluateModifiedDelay(vModifiedSeeds, localWorstAT);

    int newDriverFanoutActual = Abc_ObjFanoutNum(pDriver);
    int newDriverAT = oldDriverAT - (totalFanouts - newDriverFanoutActual);

    bool isBeneficial = false;
    if (newGlobalDelay < oldGlobalDelay) {
        isBeneficial = true;
    } else if (newGlobalDelay == oldGlobalDelay) {
        if (newDriverAT < oldDriverAT && localWorstAT <= oldGlobalDelay) {
            isBeneficial = true;
        }
    }

    if (!isBeneficial) {
        rollbackChanges();
        return false;
    }

    maxDelay_ = newGlobalDelay;
    return true;
}

bool PostMapBufferOptimizer::Run() {
    if (!pNtk_ || !Abc_NtkIsMappedLogic(pNtk_) || !pGateInv_) {
        Abc_Print(-1, "[IWLS2027-Stage3] Error: Network must be mapped with valid library first.\n");
        return false;
    }

    ComputeMappedSTA();
    int initialDelay = maxDelay_;
    double initialArea = ComputeMappedArea();
    double areaBudget = initialArea * (1.0 + cfg_.maxAreaOverhead);

    // 建立 iwls27.genlib 的 4-Input P-Class 最小面積資料庫
    auto pClassDb = BuildLibraryPClassDb(pLib_);

    bool fChanged = false;
    int resynNodes = 0;
    int bufferedNodes = 0;

    // ------------------------------------------------------------------------
    // 階段 A（ASP-DAC '25 依賴割集重合成）：在緩衝前先壓縮 MFFC 電晶體面積，不推高延遲
    // ------------------------------------------------------------------------
    Vec_Ptr_t* vDfsNodes = Abc_NtkDfs(pNtk_, 0);
    if (vDfsNodes) {
        Abc_Obj_t* pTarget;
        int idx;
        Vec_PtrForEachEntry(Abc_Obj_t*, vDfsNodes, pTarget, idx) {
            if (!Abc_ObjIsNode(pTarget) || Abc_ObjFanoutNum(pTarget) == 0) continue;
            if (ComputeMffcArea(pTarget) <= 2) continue;

            // 1. 標記 pTarget 的 TFO 集合（嚴格禁止選入 Divisors，100% 杜絕組合迴路！）
            std::unordered_set<int> tfoSet;
            std::queue<Abc_Obj_t*> qTfo;
            qTfo.push(pTarget);
            tfoSet.insert(pTarget->Id);
            while (!qTfo.empty()) {
                Abc_Obj_t* pCur = qTfo.front();
                qTfo.pop();
                Abc_Obj_t* pFo;
                int k;
                Abc_ObjForEachFanout(pCur, pFo, k) {
                    if (Abc_ObjIsNode(pFo) && !tfoSet.count(pFo->Id)) {
                        tfoSet.insert(pFo->Id);
                        qTfo.push(pFo);
                    }
                }
            }

            // 2. 向上收集最多 6 個視窗基底葉節點（Window Leaves）與內部節點
            std::vector<Abc_Obj_t*> vWinLeaves;
            std::vector<Abc_Obj_t*> vWinInternal;
            std::unordered_set<int> winSet;
            std::queue<Abc_Obj_t*> qUp;
            qUp.push(pTarget);
            winSet.insert(pTarget->Id);

            while (!qUp.empty() && (int)(vWinLeaves.size() + qUp.size()) <= 6) {
                Abc_Obj_t* pCur = qUp.front();
                qUp.pop();
                if (!Abc_ObjIsNode(pCur) || Abc_ObjFaninNum(pCur) == 0) {
                    vWinLeaves.push_back(pCur);
                    continue;
                }
                vWinInternal.push_back(pCur);
                Abc_Obj_t* pFanin;
                int k;
                Abc_ObjForEachFanin(pCur, pFanin, k) {
                    if (!winSet.count(pFanin->Id)) {
                        winSet.insert(pFanin->Id);
                        qUp.push(pFanin);
                    }
                }
            }
            while (!qUp.empty()) {
                vWinLeaves.push_back(qUp.front());
                qUp.pop();
            }
            if (vWinLeaves.empty() || vWinLeaves.size() > 6) continue;

            // 3. 擴充非 TFI 側邊除數（Side Divisors：其所有輸入皆在 winSet 內且不在 tfoSet 中）
            std::vector<Abc_Obj_t*> vDivisors = vWinLeaves;
            for (Abc_Obj_t* pInt : vWinInternal) {
                if (pInt != pTarget) vDivisors.push_back(pInt);
            }
            std::vector<Abc_Obj_t*> vBaseSnapshot = vDivisors;
            for (Abc_Obj_t* pBase : vBaseSnapshot) {
                Abc_Obj_t* pFo;
                int k;
                Abc_ObjForEachFanout(pBase, pFo, k) {
                    if (!Abc_ObjIsNode(pFo) || winSet.count(pFo->Id) || tfoSet.count(pFo->Id)) continue;
                    bool allInWin = true;
                    Abc_Obj_t* pIn;
                    int p;
                    Abc_ObjForEachFanin(pFo, pIn, p) {
                        if (!winSet.count(pIn->Id)) { allInWin = false; break; }
                    }
                    if (allInWin) {
                        winSet.insert(pFo->Id);
                        vWinInternal.push_back(pFo);
                        vDivisors.push_back(pFo);
                    }
                }
            }

            // 4. 在 6-input 視窗上進行 64-bit 窮舉模擬，建立 phiMap（嚴格拓撲後序 DFS）
            int nLeaves = (int)vWinLeaves.size();
            int simBits = 1 << nLeaves;
            std::unordered_map<int, uint64_t> phiMap;
            std::unordered_set<int> leafSet;
            for (int i = 0; i < nLeaves; ++i) {
                uint64_t mask = 0;
                for (int m = 0; m < simBits; ++m) {
                    if ((m >> i) & 1) mask |= (1ULL << m);
                }
                phiMap[vWinLeaves[i]->Id] = mask;
                leafSet.insert(vWinLeaves[i]->Id);
            }

            std::vector<Abc_Obj_t*> strictTopoNodes;
            std::unordered_set<int> simVisited;
            auto buildTopo = [&](auto& self, Abc_Obj_t* pCur) -> void {
                if (!pCur || !Abc_ObjIsNode(pCur) || leafSet.count(pCur->Id) || simVisited.count(pCur->Id)) return;
                simVisited.insert(pCur->Id);
                Abc_Obj_t* pIn;
                int k;
                Abc_ObjForEachFanin(pCur, pIn, k) {
                    self(self, pIn);
                }
                strictTopoNodes.push_back(pCur);
            };
            buildTopo(buildTopo, pTarget);
            for (Abc_Obj_t* pSide : vDivisors) {
                buildTopo(buildTopo, pSide);
            }

            for (Abc_Obj_t* pNode : strictTopoNodes) {
                Mio_Gate_t* pGate = (Mio_Gate_t*)pNode->pData;
                if (!pGate) continue;
                word uTruth = Mio_GateReadTruth(pGate);
                int nPins = Mio_GateReadPinNum(pGate);
                uint64_t outPhi = 0;
                if (nPins == 0) {
                    outPhi = (uTruth & 1ULL) ? ~0ULL : 0ULL;
                } else if (nPins <= 6) {
                    for (int m = 0; m < simBits; ++m) {
                        int gMin = 0;
                        for (int p = 0; p < nPins; ++p) {
                            Abc_Obj_t* pIn = Abc_ObjFanin(pNode, p);
                            auto it = phiMap.find(pIn->Id);
                            if (it != phiMap.end() && ((it->second >> m) & 1ULL)) {
                                gMin |= (1 << p);
                            }
                        }
                        if ((uTruth >> gMin) & 1ULL) outPhi |= (1ULL << m);
                    }
                }
                phiMap[pNode->Id] = outPhi;
            }

            if (ResynthesizeWithDependencyCut(pTarget, vDivisors, phiMap, simBits, pClassDb)) {
                resynNodes++;
                fChanged = true;
            }
        }
        Vec_PtrFree(vDfsNodes);
    }

    int sweptAfterResyn = SweepDanglingGates();
    if (sweptAfterResyn > 0) {
        Abc_Print(1, "[IWLS2027-Stage3] Dependency-Cut Resynthesis compacted %d nodes (swept %d gates)!\n",
                  resynNodes, sweptAfterResyn);
    }

    // ------------------------------------------------------------------------
    // 階段 B（高扇出緩衝樹與德摩根對偶極性吸收）：壓低線性扇出延遲懲罰
    // ------------------------------------------------------------------------
    for (int iter = 0; iter < 4; ++iter) {
        ComputeMappedSTA();
        if (ComputeMappedArea() >= areaBudget) break;

        struct CandDriver {
            Abc_Obj_t* pObj;
            int slack;
            int fanout;
            bool operator<(const CandDriver& other) const {
                if (slack != other.slack) return slack < other.slack;
                return fanout > other.fanout;
            }
        };

        std::vector<CandDriver> vCands;
        Abc_Obj_t* pObj;
        int i;
        Abc_NtkForEachNode(pNtk_, pObj, i) {
            Mio_Gate_t* pGate = (Mio_Gate_t*)pObj->pData;
            if (!pGate || Mio_GateReadPinNum(pGate) == 0) continue;

            int f = Abc_ObjFanoutNum(pObj);
            int slack = vSlack_[pObj->Id];
            if (f >= cfg_.fanoutThreshold && slack <= cfg_.slackMargin) {
                vCands.push_back({pObj, slack, f});
            }
        }

        if (vCands.empty()) break;
        std::sort(vCands.begin(), vCands.end());

        bool iterChanged = false;
        for (const auto& cand : vCands) {
            if (ComputeMappedArea() >= areaBudget) break;
            if (Abc_ObjFanoutNum(cand.pObj) < cfg_.fanoutThreshold) continue;

            if (BufferAndAbsorbNode(cand.pObj)) {
                iterChanged = true;
                fChanged = true;
                bufferedNodes++;
            }
        }

        int swept = SweepDanglingGates();
        if (swept > 0) {
            Abc_Print(1, "[IWLS2027-Stage3] Polarity Absorption absorbed & removed %d redundant gates!\n", swept);
        }

        if (!iterChanged) break;
    }

    if (fChanged) {
        ComputeMappedSTA();
    }
    Abc_Print(1, "[IWLS2027-Stage3] Post-Map Resyn & Buffering Done! Resyn %d | Buffered %d nets | Delay: %d -> %d | Area: %.0f -> %.0f\n",
              resynNodes, bufferedNodes, initialDelay, maxDelay_, initialArea, ComputeMappedArea());
    return fChanged;
}