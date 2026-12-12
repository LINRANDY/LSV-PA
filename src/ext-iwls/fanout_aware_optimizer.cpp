#include "fanout_aware_optimizer.h"
#include <random>

FanoutAwareOptimizer::FanoutAwareOptimizer(Abc_Ntk_t* pNtk, const OptimizerConfig& config)
    : pNtk_(pNtk), config_(config), globalCriticalDelay_(0), simSlotCursor_(0) {
    Abc_NtkLevel(pNtk_);
    ComputeTimingAnalysis(vArrivalTimes_, vRequiredTimes_, vSlack_, globalCriticalDelay_);
    InitSimulation();
}

// 1024-bit 確定性平行邏輯模擬初始化（固定種子 2027，杜絕跨指令亂數污染）
void FanoutAwareOptimizer::InitSimulation() {
    int nObjs = Abc_NtkObjNumMax(pNtk_);
    vSim_.assign(nObjs, std::vector<uint64_t>(SIM_WORDS, 0));

    std::mt19937_64 rng(2027);

    Abc_Obj_t* pConst1 = Abc_AigConst1(pNtk_);
    if (pConst1) {
        for (int w = 0; w < SIM_WORDS; ++w) {
            vSim_[pConst1->Id][w] = ~0ULL;
        }
    }

    Abc_Obj_t* pObj;
    int i;
    Abc_NtkForEachPi(pNtk_, pObj, i) {
        for (int w = 0; w < SIM_WORDS; ++w) {
            vSim_[pObj->Id][w] = rng();
        }
    }

    Vec_Ptr_t* vNodes = Abc_NtkDfs(pNtk_, 0);
    if (!vNodes) return;

    Vec_PtrForEachEntry(Abc_Obj_t*, vNodes, pObj, i) {
        if (Abc_ObjIsNode(pObj)) {
            Abc_Obj_t* pF0 = Abc_ObjFanin0(pObj);
            Abc_Obj_t* pF1 = Abc_ObjFanin1(pObj);
            bool c0 = Abc_ObjFaninC0(pObj);
            bool c1 = Abc_ObjFaninC1(pObj);

            for (int w = 0; w < SIM_WORDS; ++w) {
                uint64_t val0 = c0 ? ~vSim_[pF0->Id][w] : vSim_[pF0->Id][w];
                uint64_t val1 = c1 ? ~vSim_[pF1->Id][w] : vSim_[pF1->Id][w];
                vSim_[pObj->Id][w] = val0 & val1;
            }
        }
    }
    Vec_PtrFree(vNodes);
}

// 確保 vSim_ 陣列容量足以容納動態新增的 RAR 輔助節點
void FanoutAwareOptimizer::UpdateSimulationTfo(Abc_Obj_t* pTarget) {
    int nObjs = Abc_NtkObjNumMax(pNtk_);
    if ((int)vSim_.size() < nObjs) {
        vSim_.resize(nObjs, std::vector<uint64_t>(SIM_WORDS, 0));
    }

    Abc_Obj_t* pF0 = Abc_ObjFanin0(pTarget);
    Abc_Obj_t* pF1 = Abc_ObjFanin1(pTarget);
    bool c0 = Abc_ObjFaninC0(pTarget);
    bool c1 = Abc_ObjFaninC1(pTarget);

    bool targetChanged = false;
    for (int w = 0; w < SIM_WORDS; ++w) {
        uint64_t val0 = c0 ? ~vSim_[pF0->Id][w] : vSim_[pF0->Id][w];
        uint64_t val1 = c1 ? ~vSim_[pF1->Id][w] : vSim_[pF1->Id][w];
        uint64_t nextVal = val0 & val1;
        if (nextVal != vSim_[pTarget->Id][w]) {
            vSim_[pTarget->Id][w] = nextVal;
            targetChanged = true;
        }
    }

    if (!targetChanged) return;

    auto cmpLevel = [](Abc_Obj_t* a, Abc_Obj_t* b) {
        if (Abc_ObjLevel(a) != Abc_ObjLevel(b))
            return Abc_ObjLevel(a) > Abc_ObjLevel(b);
        return a->Id > b->Id;
    };
    std::priority_queue<Abc_Obj_t*, std::vector<Abc_Obj_t*>, decltype(cmpLevel)> pq(cmpLevel);
    std::unordered_set<int> inQueue;

    auto pushFanouts = [&](Abc_Obj_t* pNode) {
        Abc_Obj_t* pFo;
        int k;
        Abc_ObjForEachFanout(pNode, pFo, k) {
            if (Abc_ObjIsPo(pFo)) {
                vSim_[pFo->Id] = vSim_[pNode->Id];
            } else if (Abc_ObjIsNode(pFo) && !inQueue.count(pFo->Id)) {
                inQueue.insert(pFo->Id);
                pq.push(pFo);
            }
        }
    };

    pushFanouts(pTarget);

    while (!pq.empty()) {
        Abc_Obj_t* pCur = pq.top();
        pq.pop();
        inQueue.erase(pCur->Id);

        Abc_Obj_t* pIn0 = Abc_ObjFanin0(pCur);
        Abc_Obj_t* pIn1 = Abc_ObjFanin1(pCur);
        bool inv0 = Abc_ObjFaninC0(pCur);
        bool inv1 = Abc_ObjFaninC1(pCur);

        bool changed = false;
        for (int w = 0; w < SIM_WORDS; ++w) {
            uint64_t val0 = inv0 ? ~vSim_[pIn0->Id][w] : vSim_[pIn0->Id][w];
            uint64_t val1 = inv1 ? ~vSim_[pIn1->Id][w] : vSim_[pIn1->Id][w];
            uint64_t nextVal = val0 & val1;
            if (nextVal != vSim_[pCur->Id][w]) {
                vSim_[pCur->Id][w] = nextVal;
                changed = true;
            }
        }

        if (changed) {
            pushFanouts(pCur);
        }
    }
}

// 提取 SAT 反例並進行 Round-Robin 位元覆寫
void FanoutAwareOptimizer::RecordCounterexample(const int* pModel) {
    if (!pModel) return;
    int wordIdx = simSlotCursor_ / 64;
    uint64_t bitMask = 1ULL << (simSlotCursor_ % 64);

    Abc_Obj_t* pPi;
    int i;
    Abc_NtkForEachPi(pNtk_, pPi, i) {
        if (pModel[i]) vSim_[pPi->Id][wordIdx] |= bitMask;
        else           vSim_[pPi->Id][wordIdx] &= ~bitMask;
    }

    Vec_Ptr_t* vNodes = Abc_NtkDfs(pNtk_, 0);
    if (vNodes) {
        Abc_Obj_t* pObj;
        Vec_PtrForEachEntry(Abc_Obj_t*, vNodes, pObj, i) {
            if (!Abc_ObjIsNode(pObj)) continue;
            Abc_Obj_t* pF0 = Abc_ObjFanin0(pObj);
            Abc_Obj_t* pF1 = Abc_ObjFanin1(pObj);
            uint64_t val0 = Abc_ObjFaninC0(pObj) ? ~vSim_[pF0->Id][wordIdx] : vSim_[pF0->Id][wordIdx];
            uint64_t val1 = Abc_ObjFaninC1(pObj) ? ~vSim_[pF1->Id][wordIdx] : vSim_[pF1->Id][wordIdx];
            vSim_[pObj->Id][wordIdx] = val0 & val1;
        }
        Vec_PtrFree(vNodes);
    }

    simSlotCursor_ = (simSlotCursor_ + 1) % (SIM_WORDS * 64);
}

bool FanoutAwareOptimizer::IsInTfo(Abc_Obj_t* pTarget, Abc_Obj_t* pDivisor) {
    if (pTarget == pDivisor) return true;
    if (Abc_ObjLevel(pDivisor) <= Abc_ObjLevel(pTarget)) return false;

    std::queue<Abc_Obj_t*> q;
    std::vector<int> visited(Abc_NtkObjNumMax(pNtk_), 0);
    q.push(pTarget);
    visited[pTarget->Id] = 1;

    while (!q.empty()) {
        Abc_Obj_t* pCur = q.front();
        q.pop();

        if (pCur == pDivisor) return true;

        Abc_Obj_t* pFanout;
        int k;
        Abc_ObjForEachFanout(pCur, pFanout, k) {
            if (!visited[pFanout->Id] && Abc_ObjLevel(pFanout) <= Abc_ObjLevel(pDivisor)) {
                visited[pFanout->Id] = 1;
                q.push(pFanout);
            }
        }
    }
    return false;
}

void FanoutAwareOptimizer::CollectGlobalDivisors(Abc_Obj_t* pTarget, std::vector<Abc_Obj_t*>& vDivisors) {
    vDivisors.clear();
    int targetLevel = Abc_ObjLevel(pTarget);
    int targetId = pTarget->Id;
    int nObjs = Abc_NtkObjNumMax(pNtk_);

    std::vector<Abc_Obj_t*> vLeaves;
    std::vector<int> visited(nObjs, 0);
    std::queue<std::pair<Abc_Obj_t*, int>> qUp;

    visited[targetId] = 1;
    Abc_Obj_t* pFanin0 = Abc_ObjFanin0(pTarget);
    Abc_Obj_t* pFanin1 = Abc_ObjFanin1(pTarget);
    visited[pFanin0->Id] = 1;
    visited[pFanin1->Id] = 1;

    qUp.push({pFanin0, 1});
    qUp.push({pFanin1, 1});

    while (!qUp.empty()) {
        auto [pCur, d] = qUp.front();
        qUp.pop();
        vLeaves.push_back(pCur);

        if (d < config_.localWindowSize && Abc_ObjIsNode(pCur)) {
            for (int k = 0; k < 2; ++k) {
                Abc_Obj_t* pNext = (k == 0) ? Abc_ObjFanin0(pCur) : Abc_ObjFanin1(pCur);
                if (!visited[pNext->Id]) {
                    visited[pNext->Id] = 1;
                    qUp.push({pNext, d + 1});
                }
            }
        }
    }

    std::queue<std::pair<Abc_Obj_t*, int>> qDown;
    std::vector<int> collected(nObjs, 0);

    for (Abc_Obj_t* pLeaf : vLeaves) {
        qDown.push({pLeaf, 0});
    }

    while (!qDown.empty()) {
        auto [pCur, d] = qDown.front();
        qDown.pop();

        Abc_Obj_t* pFanout;
        int k;
        Abc_ObjForEachFanout(pCur, pFanout, k) {
            if (!Abc_ObjIsNode(pFanout)) continue;
            if (pFanout == pTarget) continue;
            if (collected[pFanout->Id]) continue;

            if (Abc_ObjLevel(pFanout) > targetLevel) continue;

            collected[pFanout->Id] = 1;

            if (pFanout == pFanin0 || pFanout == pFanin1) {
                if (d + 1 <= 2) qDown.push({pFanout, d + 1});
                continue;
            }

            if (Abc_ObjFanoutNum(pFanout) >= config_.maxFanoutLimit) continue;
            if (config_.beta > 0.0 && IsOnCriticalPath(pFanout) && vSlack_[pFanout->Id] < 1) continue;

            vDivisors.push_back(pFanout);
            if ((int)vDivisors.size() >= config_.maxDivisorCandidates) return;

            if (d + 1 <= 2) {
                qDown.push({pFanout, d + 1});
            }
        }
    }
}

bool FanoutAwareOptimizer::PassEarlyPruning(Abc_Obj_t* pTarget, Abc_Obj_t* pDivisor) {
    if (pDivisor == Abc_ObjFanin0(pTarget) || pDivisor == Abc_ObjFanin1(pTarget)) return false;
    if (Abc_ObjFanoutNum(pDivisor) >= config_.maxFanoutLimit) return false;
    if (config_.beta > 0.0 && IsOnCriticalPath(pDivisor) && vSlack_[pDivisor->Id] < 1) return false;
    if (IsInTfo(pTarget, pDivisor)) return false;
    if (std::abs(Abc_ObjLevel(pTarget) - Abc_ObjLevel(pDivisor)) > 8) {
        return false;
    }
    return true;
}

bool FanoutAwareOptimizer::IsOnCriticalPath(Abc_Obj_t* pObj) const {
    if (pObj->Id >= (int)vSlack_.size()) return false;
    return (vSlack_[pObj->Id] <= 0);
}

void FanoutAwareOptimizer::SafePatchFanin(Abc_Obj_t* pObj, int iFanin, Abc_Obj_t* pOldFanin, Abc_Obj_t* pNewFanin, int newCompl) {
    if (pOldFanin != pNewFanin) {
        Abc_ObjPatchFanin(pObj, pOldFanin, pNewFanin);
    }
    if (iFanin == 0) pObj->fCompl0 = newCompl;
    else             pObj->fCompl1 = newCompl;
}

void FanoutAwareOptimizer::CollectDownstreamRoots(Abc_Obj_t* pTarget, Vec_Ptr_t* vRoots) {
    Vec_PtrClear(vRoots);
    int nObjs = Abc_NtkObjNumMax(pNtk_);
    std::vector<int> fanoutMark(nObjs, 0);

    int directFanoutCount = Abc_ObjFanoutNum(pTarget);
    if (directFanoutCount > 6) {
        Abc_Obj_t* pF;
        int k;
        Abc_ObjForEachFanout(pTarget, pF, k) {
            Vec_PtrPush(vRoots, pF);
            if (Vec_PtrSize(vRoots) >= 8) break;
        }
        std::sort((Abc_Obj_t**)Vec_PtrArray(vRoots), 
                  (Abc_Obj_t**)Vec_PtrArray(vRoots) + Vec_PtrSize(vRoots), 
                  [](Abc_Obj_t* a, Abc_Obj_t* b) { return a->Id < b->Id; });
        return;
    }

    Abc_Obj_t* pF;
    int k;
    Abc_ObjForEachFanout(pTarget, pF, k) {
        fanoutMark[pF->Id] = 1;
    }

    std::vector<int> reconvMark(nObjs, 0);
    Abc_ObjForEachFanout(pTarget, pF, k) {
        if (!Abc_ObjIsNode(pF)) continue;
        if (Abc_ObjFanoutNum(pF) > 4) continue;

        Abc_Obj_t* pGrandFanout;
        int m;
        Abc_ObjForEachFanout(pF, pGrandFanout, m) {
            if (!Abc_ObjIsNode(pGrandFanout)) continue;
            Abc_Obj_t* pOtherFanin0 = Abc_ObjFanin0(pGrandFanout);
            Abc_Obj_t* pOtherFanin1 = Abc_ObjFanin1(pGrandFanout);
            if ((pOtherFanin0 != pF && fanoutMark[pOtherFanin0->Id]) ||
                (pOtherFanin1 != pF && fanoutMark[pOtherFanin1->Id])) {
                reconvMark[pGrandFanout->Id] = 1;
            }
        }
    }

    std::vector<int> added(nObjs, 0);
    Abc_ObjForEachFanout(pTarget, pF, k) {
        if (Abc_ObjIsPo(pF)) {
            if (!added[pF->Id]) {
                Vec_PtrPush(vRoots, pF);
                added[pF->Id] = 1;
            }
            continue;
        }

        bool goesToReconv = false;
        Abc_Obj_t* pGrandFanout;
        int m;
        Abc_ObjForEachFanout(pF, pGrandFanout, m) {
            if (reconvMark[pGrandFanout->Id]) {
                goesToReconv = true;
                if (!added[pGrandFanout->Id]) {
                    Vec_PtrPush(vRoots, pGrandFanout);
                    added[pGrandFanout->Id] = 1;
                }
            }
        }

        if (!goesToReconv && !added[pF->Id]) {
            Vec_PtrPush(vRoots, pF);
            added[pF->Id] = 1;
        }
    }

    std::sort((Abc_Obj_t**)Vec_PtrArray(vRoots), 
              (Abc_Obj_t**)Vec_PtrArray(vRoots) + Vec_PtrSize(vRoots), 
              [](Abc_Obj_t* a, Abc_Obj_t* b) {
                  return a->Id < b->Id;
              });
}

bool FanoutAwareOptimizer::CheckOdcSimulationMatch(
    Abc_Obj_t* pTarget, Abc_Obj_t* pDivisor, bool fCompl, int iFanin, const Vec_Ptr_t* vRoots) 
{
    Abc_Obj_t* pOther = (iFanin == 0) ? Abc_ObjFanin1(pTarget) : Abc_ObjFanin0(pTarget);
    bool cOther = (iFanin == 0) ? Abc_ObjFaninC1(pTarget) : Abc_ObjFaninC0(pTarget);

    std::unordered_map<int, std::vector<uint64_t>> simOverride;

    std::vector<uint64_t> vTargetNew(SIM_WORDS);
    for (int w = 0; w < SIM_WORDS; ++w) {
        uint64_t valOther = cOther ? ~vSim_[pOther->Id][w] : vSim_[pOther->Id][w];
        uint64_t newDivVal = fCompl ? ~vSim_[pDivisor->Id][w] : vSim_[pDivisor->Id][w];
        vTargetNew[w] = newDivVal & valOther;
    }
    simOverride[pTarget->Id] = std::move(vTargetNew);

    Abc_Obj_t* pFo;
    int k;
    Abc_ObjForEachFanout(pTarget, pFo, k) {
        if (!Abc_ObjIsNode(pFo)) continue;
        Abc_Obj_t* pF0 = Abc_ObjFanin0(pFo);
        Abc_Obj_t* pF1 = Abc_ObjFanin1(pFo);
        bool c0 = Abc_ObjFaninC0(pFo);
        bool c1 = Abc_ObjFaninC1(pFo);

        const auto& sim0 = (pF0 == pTarget) ? simOverride[pTarget->Id] : vSim_[pF0->Id];
        const auto& sim1 = (pF1 == pTarget) ? simOverride[pTarget->Id] : vSim_[pF1->Id];

        std::vector<uint64_t> vFoNew(SIM_WORDS);
        for (int w = 0; w < SIM_WORDS; ++w) {
            uint64_t in0 = c0 ? ~sim0[w] : sim0[w];
            uint64_t in1 = c1 ? ~sim1[w] : sim1[w];
            vFoNew[w] = in0 & in1;
        }
        simOverride[pFo->Id] = std::move(vFoNew);
    }

    Abc_Obj_t* pRoot;
    int i;
    Vec_PtrForEachEntry(Abc_Obj_t*, const_cast<Vec_Ptr_t*>(vRoots), pRoot, i) {
        Abc_Obj_t* pEvalNode = Abc_ObjIsPo(pRoot) ? Abc_ObjFanin0(pRoot) : pRoot;
        if (!Abc_ObjIsNode(pEvalNode)) continue;

        auto it = simOverride.find(pEvalNode->Id);
        if (it != simOverride.end()) {
            if (it->second != vSim_[pEvalNode->Id]) return false;
        } else {
            Abc_Obj_t* pF0 = Abc_ObjFanin0(pEvalNode);
            Abc_Obj_t* pF1 = Abc_ObjFanin1(pEvalNode);
            bool c0 = Abc_ObjFaninC0(pEvalNode);
            bool c1 = Abc_ObjFaninC1(pEvalNode);

            auto it0 = simOverride.find(pF0->Id);
            auto it1 = simOverride.find(pF1->Id);
            const auto& sim0 = (it0 != simOverride.end()) ? it0->second : vSim_[pF0->Id];
            const auto& sim1 = (it1 != simOverride.end()) ? it1->second : vSim_[pF1->Id];

            for (int w = 0; w < SIM_WORDS; ++w) {
                uint64_t in0 = c0 ? ~sim0[w] : sim0[w];
                uint64_t in1 = c1 ? ~sim1[w] : sim1[w];
                if ((in0 & in1) != vSim_[pEvalNode->Id][w]) {
                    return false;
                }
            }
        }
    }
    return true;
}

bool FanoutAwareOptimizer::CheckFeasibilityOdcWindow(
    Abc_Obj_t* pTarget, Abc_Obj_t* pOldFanin, Abc_Obj_t* pDivisor, bool fCompl, int iFanin, Vec_Ptr_t* vRoots) 
{
    int oldCompl = (iFanin == 0) ? Abc_ObjFaninC0(pTarget) : Abc_ObjFaninC1(pTarget);

    Abc_NtkCleanCopy(pNtk_);
    Abc_Ntk_t* pWinOrig = Abc_NtkCreateConeArray(pNtk_, vRoots, 1);
    if (!pWinOrig) return false;

    SafePatchFanin(pTarget, iFanin, pOldFanin, pDivisor, fCompl ? 1 : 0);

    Abc_NtkCleanCopy(pNtk_);
    Abc_Ntk_t* pWinNew = Abc_NtkCreateConeArray(pNtk_, vRoots, 1);

    SafePatchFanin(pTarget, iFanin, pDivisor, pOldFanin, oldCompl);
    Abc_NtkCleanCopy(pNtk_);

    if (!pWinNew) {
        Abc_NtkDelete(pWinOrig);
        return false;
    }

    Abc_Ntk_t* pMiter = Abc_NtkMiter(pWinOrig, pWinNew, 1, 0, 0, 0);
    int status = -1;
    if (pMiter) {
        status = Abc_NtkMiterSat(pMiter, (ABC_INT64_T)config_.nConflictLimit, (ABC_INT64_T)0, 0, NULL, NULL);
        if (status == 0 && pMiter->pModel) {
            RecordCounterexample(pMiter->pModel);
        }
        Abc_NtkDelete(pMiter);
    }

    Abc_NtkDelete(pWinNew);
    Abc_NtkDelete(pWinOrig);

    return (status == 1);
}

void FanoutAwareOptimizer::ComputeTimingAnalysis(std::vector<int>& vAT, std::vector<int>& vRT, 
                                                std::vector<int>& vSlack, int& maxDelay) {
    int nObjs = Abc_NtkObjNumMax(pNtk_);
    vAT.assign(nObjs, 0);
    vRT.assign(nObjs, 999999);
    vSlack.assign(nObjs, 0);
    maxDelay = 0;

    Vec_Ptr_t* vNodes = Abc_NtkDfs(pNtk_, 0);
    if (!vNodes) return;

    Abc_Obj_t* pObj;
    int i;

    Vec_PtrForEachEntry(Abc_Obj_t*, vNodes, pObj, i) {
        if (Abc_ObjIsNode(pObj)) {
            Abc_Obj_t* pFanin0 = Abc_ObjFanin0(pObj);
            Abc_Obj_t* pFanin1 = Abc_ObjFanin1(pObj);

            int at0 = vAT[pFanin0->Id];
            int at1 = vAT[pFanin1->Id];
            int fanout = Abc_ObjFanoutNum(pObj);

            int currentAT = std::max(at0, at1) + 1 + std::max(0, fanout - 1);
            vAT[pObj->Id] = currentAT;

            if (currentAT > maxDelay) {
                maxDelay = currentAT;
            }
        }
    }

    Abc_NtkForEachPo(pNtk_, pObj, i) {
        Abc_Obj_t* pDriver = Abc_ObjFanin0(pObj);
        int atDriver = vAT[pDriver->Id];
        vAT[pObj->Id] = atDriver;
        if (atDriver > maxDelay) {
            maxDelay = atDriver;
        }
    }

    Abc_NtkForEachPo(pNtk_, pObj, i) {
        vRT[pObj->Id] = maxDelay;
        Abc_Obj_t* pDriver = Abc_ObjFanin0(pObj);
        vRT[pDriver->Id] = std::min(vRT[pDriver->Id], maxDelay);
    }

    for (i = Vec_PtrSize(vNodes) - 1; i >= 0; --i) {
        pObj = (Abc_Obj_t*)Vec_PtrEntry(vNodes, i);
        if (Abc_ObjIsNode(pObj)) {
            int fanout = Abc_ObjFanoutNum(pObj);
            int gateDelay = 1 + std::max(0, fanout - 1);
            int rtRequiredBeforeGate = vRT[pObj->Id] - gateDelay;

            Abc_Obj_t* pFanin0 = Abc_ObjFanin0(pObj);
            Abc_Obj_t* pFanin1 = Abc_ObjFanin1(pObj);

            vRT[pFanin0->Id] = std::min(vRT[pFanin0->Id], rtRequiredBeforeGate);
            vRT[pFanin1->Id] = std::min(vRT[pFanin1->Id], rtRequiredBeforeGate);
        }
    }

    Vec_PtrForEachEntry(Abc_Obj_t*, vNodes, pObj, i) {
        vSlack[pObj->Id] = vRT[pObj->Id] - vAT[pObj->Id];
    }

    Vec_PtrFree(vNodes);
}

// 局部增量延遲評估（僅更新受影響的 TFO 子圖 AT，不破壞現有 vArrivalTimes_）
int FanoutAwareOptimizer::EvaluateIncrementalDelay(
    Abc_Obj_t* pTarget, Abc_Obj_t* pOldFanin, Abc_Obj_t* pDivisor, 
    std::unordered_map<int, int>& outTempAT) 
{
    outTempAT.clear();
    int localMaxAT = 0;

    auto getAT = [&](Abc_Obj_t* pObj) -> int {
        if (!Abc_ObjIsNode(pObj)) return 0;
        auto it = outTempAT.find(pObj->Id);
        if (it != outTempAT.end()) return it->second;
        return (pObj->Id < (int)vArrivalTimes_.size()) ? vArrivalTimes_[pObj->Id] : 0;
    };

    auto cmpLevel = [](Abc_Obj_t* a, Abc_Obj_t* b) {
        if (Abc_ObjLevel(a) != Abc_ObjLevel(b))
            return Abc_ObjLevel(a) > Abc_ObjLevel(b);
        return a->Id > b->Id;
    };
    std::priority_queue<Abc_Obj_t*, std::vector<Abc_Obj_t*>, decltype(cmpLevel)> pq(cmpLevel);
    std::unordered_set<int> inQueue;

    auto pushSeed = [&](Abc_Obj_t* pObj) {
        if (pObj && Abc_ObjIsNode(pObj) && !inQueue.count(pObj->Id)) {
            inQueue.insert(pObj->Id);
            pq.push(pObj);
        }
    };

    pushSeed(pOldFanin);
    pushSeed(pDivisor);
    pushSeed(pTarget);

    while (!pq.empty()) {
        Abc_Obj_t* pCur = pq.top();
        pq.pop();
        inQueue.erase(pCur->Id);

        int at0 = getAT(Abc_ObjFanin0(pCur));
        int at1 = getAT(Abc_ObjFanin1(pCur));
        int fanout = Abc_ObjFanoutNum(pCur);
        int newAT = std::max(at0, at1) + 1 + std::max(0, fanout - 1);

        int oldAT = getAT(pCur);
        if (newAT != oldAT) {
            outTempAT[pCur->Id] = newAT;
            localMaxAT = std::max(localMaxAT, newAT);

            Abc_Obj_t* pFo;
            int k;
            Abc_ObjForEachFanout(pCur, pFo, k) {
                if (Abc_ObjIsNode(pFo)) {
                    pushSeed(pFo);
                }
            }
        }
    }

    if (localMaxAT > globalCriticalDelay_) {
        return localMaxAT;
    }
    if (localMaxAT == globalCriticalDelay_) {
        return globalCriticalDelay_;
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

// 【方向三】Mapper 感知結構親和度評估（保護單扇出樹 + 獎勵共同 Cut 重聚）
double FanoutAwareOptimizer::EvaluateMapperAffinityBonus(Abc_Obj_t* pTarget, int iFanin, Abc_Obj_t* pDivisor) const {
    if (!Abc_ObjIsNode(pDivisor)) return 0.0;

    double bonus = 0.0;

    // 1. 單扇出樹保護懲罰：若 pDivisor 原本只有 1 個扇出（正準備與下游合併成 AOI21/OAI21），
    //    拉高扇出為 2 會迫使 Mapper 切斷 Cut 拆解成多顆 NAND/NOR
    if (Abc_ObjFanoutNum(pDivisor) == 1) {
        bonus -= 0.4 * config_.alpha;
    }

    // 2. 共同 Cut 重聚獎勵：若 pDivisor 與 pTarget 的另一條扇入 pOther 共享前級輸入，
    //    代表兩者構成小型重聚錐（k <= 4），極易在 iwls27.genlib 中映射為單一複合閘
    Abc_Obj_t* pOther = (iFanin == 0) ? Abc_ObjFanin1(pTarget) : Abc_ObjFanin0(pTarget);
    Abc_Obj_t* pDivIn0 = Abc_ObjFanin0(pDivisor);
    Abc_Obj_t* pDivIn1 = Abc_ObjFanin1(pDivisor);

    bool hasSharedInput = (pDivIn0 == pOther || pDivIn1 == pOther);
    if (!hasSharedInput && Abc_ObjIsNode(pOther)) {
        Abc_Obj_t* pOthIn0 = Abc_ObjFanin0(pOther);
        Abc_Obj_t* pOthIn1 = Abc_ObjFanin1(pOther);
        if (pDivIn0 == pOthIn0 || pDivIn0 == pOthIn1 ||
            pDivIn1 == pOthIn0 || pDivIn1 == pOthIn1) {
            hasSharedInput = true;
        }
    }

    if (hasSharedInput) {
        bonus += 0.3 * config_.alpha;
    }

    return bonus;
}

int FanoutAwareOptimizer::ComputeTotalFanoutPenalty() {
    int totalPenalty = 0;
    Abc_Obj_t* pObj;
    int i;
    Abc_NtkForEachNode(pNtk_, pObj, i) {
        int f = Abc_ObjFanoutNum(pObj);
        if (f > 1) {
            totalPenalty += (f - 1);
        }
    }
    return totalPenalty;
}

double FanoutAwareOptimizer::EvaluateGain(int deltaNodes, int deltaDelay, int deltaFanoutPenalty, double mapperBonus) {
    return config_.alpha * (-deltaNodes) 
         - config_.beta  * deltaDelay 
         - config_.gamma * deltaFanoutPenalty
         + mapperBonus;
}

bool FanoutAwareOptimizer::TrySubstitutionWithPriority(
    Abc_Obj_t* pTarget, const std::vector<Abc_Obj_t*>& vDivisors, Abc_Obj_t* pProtectedNode) 
{
    Vec_Ptr_t* vRoots = Vec_PtrAlloc(8);
    CollectDownstreamRoots(pTarget, vRoots);
    if (Vec_PtrSize(vRoots) == 0 || Vec_PtrSize(vRoots) > 10) {
        Vec_PtrFree(vRoots);
        return false;
    }

    std::vector<OdcCandidate> candList;
    Abc_Obj_t* pConst1 = Abc_AigConst1(pNtk_);

    // 優先測試常數 0/1 冗餘
    if (pConst1) {
        for (bool fCompl : {false, true}) {
            for (int iFanin = 0; iFanin < 2; ++iFanin) {
                Abc_Obj_t* pOldFanin = (iFanin == 0) ? Abc_ObjFanin0(pTarget) : Abc_ObjFanin1(pTarget);
                if (pOldFanin == pConst1) continue;
                if (pProtectedNode && pOldFanin == pProtectedNode) continue;
                if (!CheckOdcSimulationMatch(pTarget, pConst1, fCompl, iFanin, vRoots)) continue;

                OdcCandidate constCand;
                constCand.pDivisor = pConst1;
                constCand.fCompl = fCompl;
                constCand.iFanin = iFanin;
                constCand.fCanKillOld = (Abc_ObjIsNode(pOldFanin) && Abc_ObjFanoutNum(pOldFanin) == 1);
                constCand.oldFaninDelay = (pOldFanin->Id < (int)vArrivalTimes_.size()) ? vArrivalTimes_[pOldFanin->Id] : 0;
                constCand.divisorAT = 0;
                constCand.divisorFanout = 0;
                constCand.topoLevel = 0;
                candList.push_back(constCand);
            }
        }
    }

    // [新增] 0-Resub 全節點直接合併：若 pTarget 整體功能在 ODC 視窗內可由 pDivisor (或 ~pDivisor) 取代，直接消滅 pTarget 與其 MFFC
    if (config_.beta <= 1.0) {    
        for (Abc_Obj_t* pDivisor : vDivisors) {
            if (!PassEarlyPruning(pTarget, pDivisor)) continue;
            if (std::abs(Abc_ObjLevel(pTarget) - Abc_ObjLevel(pDivisor)) > 4) continue;
            if (Abc_ObjFanoutNum(pDivisor) == 1 && EvaluateMapperAffinityBonus(pTarget, 0, pDivisor) <= 0.0) continue;

            for (bool fCompl : {false, true}) {
                std::unordered_map<int, std::vector<uint64_t>> simOverride;
                std::vector<uint64_t> vNewSim(SIM_WORDS);
                for (int w = 0; w < SIM_WORDS; ++w) {
                    vNewSim[w] = fCompl ? ~vSim_[pDivisor->Id][w] : vSim_[pDivisor->Id][w];
                }
                simOverride[pTarget->Id] = std::move(vNewSim);

                bool simOk = true;
                Abc_Obj_t* pRoot;
                int rIdx;
                Vec_PtrForEachEntry(Abc_Obj_t*, vRoots, pRoot, rIdx) {
                    Abc_Obj_t* pEval = Abc_ObjIsPo(pRoot) ? Abc_ObjFanin0(pRoot) : pRoot;
                    if (!Abc_ObjIsNode(pEval) || pEval == pTarget) continue;
                    Abc_Obj_t* pF0 = Abc_ObjFanin0(pEval);
                    Abc_Obj_t* pF1 = Abc_ObjFanin1(pEval);
                    const auto& s0 = (pF0 == pTarget) ? simOverride[pTarget->Id] : vSim_[pF0->Id];
                    const auto& s1 = (pF1 == pTarget) ? simOverride[pTarget->Id] : vSim_[pF1->Id];
                    for (int w = 0; w < SIM_WORDS; ++w) {
                        uint64_t in0 = Abc_ObjFaninC0(pEval) ? ~s0[w] : s0[w];
                        uint64_t in1 = Abc_ObjFaninC1(pEval) ? ~s1[w] : s1[w];
                        if ((in0 & in1) != vSim_[pEval->Id][w]) { simOk = false; break; }
                    }
                    if (!simOk) break;
                }
                if (!simOk) continue;

                std::vector<std::pair<Abc_Obj_t*, int>> vTargetFanouts;
                Abc_Obj_t* pFo;
                int k;
                Abc_ObjForEachFanout(pTarget, pFo, k) {
                    if (Abc_ObjIsPo(pFo)) {
                        vTargetFanouts.push_back({pFo, 0});
                    } else {
                        if (Abc_ObjFanin0(pFo) == pTarget) vTargetFanouts.push_back({pFo, 0});
                        if (Abc_ObjFanin1(pFo) == pTarget) vTargetFanouts.push_back({pFo, 1});
                    }
                }
                if (vTargetFanouts.empty()) continue;

                Abc_NtkCleanCopy(pNtk_);
                Abc_Ntk_t* pWinOrig = Abc_NtkCreateConeArray(pNtk_, vRoots, 1);
                if (!pWinOrig) continue;

                std::vector<int> vOrigCompls;
                for (auto& pr : vTargetFanouts) {
                    Abc_Obj_t* pConsumer = pr.first;
                    int pin = pr.second;
                    int origC = Abc_ObjIsPo(pConsumer) ? Abc_ObjFaninC0(pConsumer)
                                : (pin == 0 ? Abc_ObjFaninC0(pConsumer) : Abc_ObjFaninC1(pConsumer));
                    vOrigCompls.push_back(origC);
                    SafePatchFanin(pConsumer, pin, pTarget, pDivisor, origC ^ (fCompl ? 1 : 0));
                }

                Abc_NtkCleanCopy(pNtk_);
                Abc_Ntk_t* pWinNew = Abc_NtkCreateConeArray(pNtk_, vRoots, 1);

                for (size_t idx = 0; idx < vTargetFanouts.size(); ++idx) {
                    SafePatchFanin(vTargetFanouts[idx].first, vTargetFanouts[idx].second, pDivisor, pTarget, vOrigCompls[idx]);
                }
                Abc_NtkCleanCopy(pNtk_);

                int status = -1;
                if (pWinNew) {
                    Abc_Ntk_t* pMiter = Abc_NtkMiter(pWinOrig, pWinNew, 1, 0, 0, 0);
                    if (pMiter) {
                        status = Abc_NtkMiterSat(pMiter, 80, 0, 0, NULL, NULL);
                        if (status == 0 && pMiter->pModel) RecordCounterexample(pMiter->pModel);
                        Abc_NtkDelete(pMiter);
                    }
                    Abc_NtkDelete(pWinNew);
                }
                Abc_NtkDelete(pWinOrig);

                if (status == 1) {
                    int oldDelay = globalCriticalDelay_;
                    for (size_t idx = 0; idx < vTargetFanouts.size(); ++idx) {
                        SafePatchFanin(vTargetFanouts[idx].first, vTargetFanouts[idx].second, pTarget, pDivisor, vOrigCompls[idx] ^ (fCompl ? 1 : 0));
                    }
                    std::unordered_map<int, int> tempAT;
                    int newDelay = EvaluateIncrementalDelay(pDivisor, pTarget, pDivisor, tempAT);
                    if (newDelay <= oldDelay) {
                        for (const auto& kv : tempAT) {
                            if (kv.first < (int)vArrivalTimes_.size()) vArrivalTimes_[kv.first] = kv.second;
                        }
                        globalCriticalDelay_ = newDelay;
                        Abc_NtkLevel(pNtk_);
                        if (newDelay != oldDelay) ComputeTimingAnalysis(vArrivalTimes_, vRequiredTimes_, vSlack_, globalCriticalDelay_);
                        UpdateSimulationTfo(pDivisor);
                        if (Abc_ObjFanoutNum(pTarget) == 0) Abc_NtkDeleteObj_rec(pTarget, 1);
                        Vec_PtrFree(vRoots);
                        return true;
                    } else {
                        for (size_t idx = 0; idx < vTargetFanouts.size(); ++idx) {
                            SafePatchFanin(vTargetFanouts[idx].first, vTargetFanouts[idx].second, pDivisor, pTarget, vOrigCompls[idx]);
                        }
                    }
                }
            }
        }
    }

    for (Abc_Obj_t* pDivisor : vDivisors) {
        if (!PassEarlyPruning(pTarget, pDivisor)) continue;
        if (std::abs(Abc_ObjLevel(pTarget) - Abc_ObjLevel(pDivisor)) > 5) continue;

        for (bool fCompl : {false, true}) {
            for (int iFanin = 0; iFanin < 2; ++iFanin) {
                Abc_Obj_t* pOldFanin = (iFanin == 0) ? Abc_ObjFanin0(pTarget) : Abc_ObjFanin1(pTarget);
                if (pDivisor == pOldFanin) continue;
                if (pProtectedNode && pOldFanin == pProtectedNode) continue;

                if (!CheckOdcSimulationMatch(pTarget, pDivisor, fCompl, iFanin, vRoots)) continue;

                OdcCandidate cand;
                cand.pDivisor = pDivisor;
                cand.fCompl = fCompl;
                cand.iFanin = iFanin;
                cand.fCanKillOld = (Abc_ObjIsNode(pOldFanin) && Abc_ObjFanoutNum(pOldFanin) == 1);
                cand.oldFaninDelay = (pOldFanin->Id < (int)vArrivalTimes_.size()) ? vArrivalTimes_[pOldFanin->Id] : 0;
                cand.divisorAT = (pDivisor->Id < (int)vArrivalTimes_.size()) ? vArrivalTimes_[pDivisor->Id] : 0;
                cand.divisorFanout = Abc_ObjFanoutNum(pDivisor);
                cand.topoLevel = Abc_ObjLevel(pDivisor);

                candList.push_back(cand);
            }
        }
    }

    std::sort(candList.begin(), candList.end());
    if (candList.size() > 16) {
        candList.resize(16);
    }

    bool substituted = false;
    int satCalls = 0;
    int strictConflictLimit = std::min(config_.nConflictLimit, 60);

    for (const auto& cand : candList) {
        if (satCalls >= 8) break;

        Abc_Obj_t* pOldFanin = (cand.iFanin == 0) ? Abc_ObjFanin0(pTarget) : Abc_ObjFanin1(pTarget);
        int oldCompl = (cand.iFanin == 0) ? Abc_ObjFaninC0(pTarget) : Abc_ObjFaninC1(pTarget);

        Abc_NtkCleanCopy(pNtk_);
        Abc_Ntk_t* pWinOrig = Abc_NtkCreateConeArray(pNtk_, vRoots, 1);
        if (!pWinOrig) continue;

        if (Abc_NtkNodeNum(pWinOrig) > 250) {
            Abc_NtkDelete(pWinOrig);
            break;
        }

        SafePatchFanin(pTarget, cand.iFanin, pOldFanin, cand.pDivisor, cand.fCompl ? 1 : 0);

        Abc_NtkCleanCopy(pNtk_);
        Abc_Ntk_t* pWinNew = Abc_NtkCreateConeArray(pNtk_, vRoots, 1);

        SafePatchFanin(pTarget, cand.iFanin, cand.pDivisor, pOldFanin, oldCompl);
        Abc_NtkCleanCopy(pNtk_);

        if (!pWinNew) {
            Abc_NtkDelete(pWinOrig);
            continue;
        }

        Abc_Ntk_t* pMiter = Abc_NtkMiter(pWinOrig, pWinNew, 1, 0, 0, 0);
        int status = -1;
        if (pMiter) {
            satCalls++;
            status = Abc_NtkMiterSat(pMiter, (ABC_INT64_T)strictConflictLimit, (ABC_INT64_T)0, 0, NULL, NULL);
            if (status == 0 && pMiter->pModel) {
                RecordCounterexample(pMiter->pModel);
            }
            Abc_NtkDelete(pMiter);
        }

        Abc_NtkDelete(pWinNew);
        Abc_NtkDelete(pWinOrig);

        if (status == -1) {
            break;
        }
        if (status != 1) {
            continue;
        }

        int deltaNodes = cand.fCanKillOld ? -1 : 0;
        int deltaFanoutPenalty = 0;
        if (Abc_ObjIsNode(pOldFanin) && Abc_ObjFanoutNum(pOldFanin) >= 2) deltaFanoutPenalty -= 1;
        if (Abc_ObjIsNode(cand.pDivisor) && Abc_ObjFanoutNum(cand.pDivisor) >= 1) deltaFanoutPenalty += 1;

        double mapperBonus = EvaluateMapperAffinityBonus(pTarget, cand.iFanin, cand.pDivisor);
        int oldDelay = globalCriticalDelay_;

        SafePatchFanin(pTarget, cand.iFanin, pOldFanin, cand.pDivisor, cand.fCompl ? 1 : 0);

        std::unordered_map<int, int> tempAT;
        int newDelay = EvaluateIncrementalDelay(pTarget, pOldFanin, cand.pDivisor, tempAT);
        int deltaDelay = newDelay - oldDelay;

        double gain = EvaluateGain(deltaNodes, deltaDelay, deltaFanoutPenalty, mapperBonus);
        if (deltaNodes >= 0 && deltaDelay >= 0) {
            gain = -1.0;
        }

        if (gain > 0) {
            for (const auto& kv : tempAT) {
                if (kv.first < (int)vArrivalTimes_.size()) {
                    vArrivalTimes_[kv.first] = kv.second;
                }
            }
            globalCriticalDelay_ = newDelay;
            Abc_NtkLevel(pNtk_);

            if (newDelay != oldDelay) {
                ComputeTimingAnalysis(vArrivalTimes_, vRequiredTimes_, vSlack_, globalCriticalDelay_);
            }

            UpdateSimulationTfo(pTarget);

            if (cand.fCanKillOld && Abc_ObjFanoutNum(pOldFanin) == 0) {
                Abc_NtkDeleteObj_rec(pOldFanin, 1);
            }

            substituted = true;
            break;
        } else {
            SafePatchFanin(pTarget, cand.iFanin, cand.pDivisor, pOldFanin, oldCompl);
        }
    }

    Vec_PtrFree(vRoots);
    return substituted;
}

// 【方向二】位元平行蘊含關係快篩：檢查 pTarget => pHelper (或 ~pHelper)
bool FanoutAwareOptimizer::IsImpliedBitParallel(Abc_Obj_t* pTarget, Abc_Obj_t* pHelper, bool fHelperCompl) const {
    if (pTarget->Id >= (int)vSim_.size() || pHelper->Id >= (int)vSim_.size()) return false;
    for (int w = 0; w < SIM_WORDS; ++w) {
        uint64_t tVal = vSim_[pTarget->Id][w];
        uint64_t hVal = fHelperCompl ? ~vSim_[pHelper->Id][w] : vSim_[pHelper->Id][w];
        if ((tVal & ~hVal) != 0ULL) {
            return false;
        }
    }
    return true;
}

// 【方向二】受控 RAR 結構擾動：新增冗餘輔助邊 -> 改變下游 ODC 遮罩 -> 嘗試拔除高扇出邊 -> 淨賺保留/無效回滾
bool FanoutAwareOptimizer::TryRarPerturbation(Abc_Obj_t* pTarget) {
    if (!Abc_ObjIsNode(pTarget) || Abc_ObjFanoutNum(pTarget) == 0) return false;

    std::vector<Abc_Obj_t*> vDivisors;
    CollectGlobalDivisors(pTarget, vDivisors);

    // 尋找蘊含輔助節點 pHelper (pTarget => pHelper)
    Abc_Obj_t* pBestHelper = nullptr;
    bool bestHelperCompl = false;
    for (Abc_Obj_t* pDiv : vDivisors) {
        if (!PassEarlyPruning(pTarget, pDiv)) continue;
        if (Abc_ObjLevel(pDiv) > Abc_ObjLevel(pTarget)) continue;
        if (IsImpliedBitParallel(pTarget, pDiv, false)) {
            pBestHelper = pDiv;
            bestHelperCompl = false;
            break;
        }
        if (IsImpliedBitParallel(pTarget, pDiv, true)) {
            pBestHelper = pDiv;
            bestHelperCompl = true;
            break;
        }
    }
    if (!pBestHelper) return false;

    // 收集 pTarget 的直接扇出作為觀察視窗邊界
    Vec_Ptr_t* vRoots = Vec_PtrAlloc(8);
    Abc_Obj_t* pFo;
    int k;
    Abc_ObjForEachFanout(pTarget, pFo, k) {
        Vec_PtrPush(vRoots, pFo);
        if (Vec_PtrSize(vRoots) >= 8) break;
    }
    if (Vec_PtrSize(vRoots) == 0) {
        Vec_PtrFree(vRoots);
        return false;
    }

    // 1. 建立冗餘輔助節點 pAux = AND(pTarget, pBestHelper)
    Abc_Obj_t* pAux = Abc_NtkCreateNode(pNtk_);
    Abc_ObjAddFanin(pAux, pTarget);
    Abc_ObjAddFanin(pAux, pBestHelper);
    pAux->fCompl0 = 0;
    pAux->fCompl1 = bestHelperCompl ? 1 : 0;

    // 確保模擬與時序陣列容量足夠
    int nObjs = Abc_NtkObjNumMax(pNtk_);
    if ((int)vSim_.size() < nObjs) vSim_.resize(nObjs, std::vector<uint64_t>(SIM_WORDS, 0));
    if ((int)vArrivalTimes_.size() < nObjs) {
        vArrivalTimes_.resize(nObjs, 0);
        vRequiredTimes_.resize(nObjs, 999999);
        vSlack_.resize(nObjs, 0);
    }

    // 暫時將 pTarget 的扇出轉移給 pAux
    std::vector<Abc_Obj_t*> vOrigFanouts;
    Abc_ObjForEachFanout(pTarget, pFo, k) {
        if (pFo != pAux) vOrigFanouts.push_back(pFo);
    }
    for (Abc_Obj_t* pFan : vOrigFanouts) {
        Abc_ObjPatchFanin(pFan, pTarget, pAux);
    }

    // 2. 透過 SAT 驗證「新增此冗餘邊後」在下游視窗內是否完全等價
    Abc_NtkCleanCopy(pNtk_);
    Abc_Ntk_t* pWinNew = Abc_NtkCreateConeArray(pNtk_, vRoots, 1);

    // 暫時還原以抽取原視窗
    for (Abc_Obj_t* pFan : vOrigFanouts) {
        Abc_ObjPatchFanin(pFan, pAux, pTarget);
    }
    Abc_NtkCleanCopy(pNtk_);
    Abc_Ntk_t* pWinOrig = Abc_NtkCreateConeArray(pNtk_, vRoots, 1);

    bool isValidAddition = false;
    if (pWinOrig && pWinNew) {
        Abc_Ntk_t* pMiter = Abc_NtkMiter(pWinOrig, pWinNew, 1, 0, 0, 0);
        if (pMiter) {
            int status = Abc_NtkMiterSat(pMiter, 60, 0, 0, NULL, NULL);
            if (status == 0 && pMiter->pModel) RecordCounterexample(pMiter->pModel);
            isValidAddition = (status == 1);
            Abc_NtkDelete(pMiter);
        }
    }
    if (pWinOrig) Abc_NtkDelete(pWinOrig);
    if (pWinNew)  Abc_NtkDelete(pWinNew);
    Vec_PtrFree(vRoots);

    if (!isValidAddition) {
        Abc_NtkDeleteObj(pAux);
        return false;
    }

    // 3. 正式掛上冗餘輔助節點，更新層級與模擬，嘗試對下游鄰居執行代換移除冗餘
    int nodesBefore = Abc_NtkNodeNum(pNtk_) - 1; // 扣除剛建的 pAux
    int delayBefore = globalCriticalDelay_;

    for (Abc_Obj_t* pFan : vOrigFanouts) {
        Abc_ObjPatchFanin(pFan, pTarget, pAux);
    }
    Abc_NtkLevel(pNtk_);
    UpdateSimulationTfo(pAux);
    ComputeTimingAnalysis(vArrivalTimes_, vRequiredTimes_, vSlack_, globalCriticalDelay_);

    bool unlockedRemoval = false;
    for (Abc_Obj_t* pDownstream : vOrigFanouts) {
        if (!Abc_ObjIsNode(pDownstream)) continue;
        std::vector<Abc_Obj_t*> vDownDivs;
        CollectGlobalDivisors(pDownstream, vDownDivs);
        // 保護 pAux 不被立刻拔掉，迫使去拔除其他高扇出/冗餘邊
        if (TrySubstitutionWithPriority(pDownstream, vDownDivs, pAux)) {
            unlockedRemoval = true;
            break;
        }
    }

    int nodesAfter = Abc_NtkNodeNum(pNtk_);
    int delayAfter = globalCriticalDelay_;

    // 4. 評估 RAR 擾動淨收益：必須消滅至少 2 顆節點（抵銷 pAux 後淨賺 >= 1 顆）或關鍵延遲顯著下降
    if (unlockedRemoval && (nodesAfter < nodesBefore || delayAfter < delayBefore)) {
        return true;
    }

    // 5. 若未解鎖更優結構，無條件回滾還原，不留下多餘的 pAux
    Abc_Obj_t* pCurFo;
    std::vector<Abc_Obj_t*> vAuxFanouts;
    Abc_ObjForEachFanout(pAux, pCurFo, k) {
        vAuxFanouts.push_back(pCurFo);
    }
    for (Abc_Obj_t* pFan : vAuxFanouts) {
        Abc_ObjPatchFanin(pFan, pAux, pTarget);
    }
    Abc_NtkDeleteObj(pAux);
    Abc_NtkLevel(pNtk_);
    ComputeTimingAnalysis(vArrivalTimes_, vRequiredTimes_, vSlack_, globalCriticalDelay_);
    UpdateSimulationTfo(pTarget);
    return false;
}

bool FanoutAwareOptimizer::RunOptimization() {
    bool fChangedOverall = false;
    int maxPasses = 4; // 提升為 4 輪動態收斂排程
    int totalSuccessCount = 0;

    for (int pass = 0; pass < maxPasses; ++pass) {
        int passSuccessCount = 0;
        std::vector<Abc_Obj_t*> vDivisors;

        Vec_Ptr_t* vNodes = Abc_NtkDfs(pNtk_, 0);
        if (!vNodes) break;

        std::vector<Abc_Obj_t*> vNodeList;
        vNodeList.reserve(Vec_PtrSize(vNodes));
        Abc_Obj_t* pTmp;
        int idx;
        Vec_PtrForEachEntry(Abc_Obj_t*, vNodes, pTmp, idx) {
            if (Abc_ObjIsNode(pTmp)) vNodeList.push_back(pTmp);
        }
        Vec_PtrFree(vNodes);

        // Multi-start 隨機化走訪：每輪使用不同隨機種子打亂同層節點順序以突破結構偏見
        if (pass > 0) {
            std::mt19937 passRng(2027 + pass * 131);
            std::shuffle(vNodeList.begin(), vNodeList.end(), passRng);
        }

        for (Abc_Obj_t* pTarget : vNodeList) {
            if (pTarget->Type == ABC_OBJ_NONE || !Abc_ObjIsNode(pTarget)) continue;
            if (Abc_ObjFanoutNum(pTarget) == 0) continue;

            CollectGlobalDivisors(pTarget, vDivisors);

            if (TrySubstitutionWithPriority(pTarget, vDivisors)) {
                passSuccessCount++;
                totalSuccessCount++;
                fChangedOverall = true;
            }
        }

        Abc_Print(1, "[IWLS2027-Stage2] Pass %d completed. Beneficial substitutions applied: %d\n", 
                  pass + 1, passSuccessCount);

        // 當單邊代換進入長尾瓶頸 (passSuccessCount < 3) 時，啟動受控 RAR 結構擾動突破局部極值
        if (passSuccessCount < 3) {
            int rarSuccess = 0;
            int rarBudget = (config_.beta <= 1.0) ? 60 : 15;
            for (Abc_Obj_t* pTarget : vNodeList) {
                if (rarBudget <= 0) break;
                if (pTarget->Type == ABC_OBJ_NONE || !Abc_ObjIsNode(pTarget)) continue;
                if (Abc_ObjFanoutNum(pTarget) >= 2 && (!IsOnCriticalPath(pTarget) || Abc_ObjFanoutNum(pTarget) >= 5)) {
                    rarBudget--;
                    if (TryRarPerturbation(pTarget)) {
                        rarSuccess++;
                        totalSuccessCount++;
                        fChangedOverall = true;
                    }
                }
            }
            if (rarSuccess > 0) {
                Abc_Print(1, "[IWLS2027-Stage2] RAR Perturbation unlocked %d non-trivial reductions!\n", rarSuccess);
            }
            if (rarSuccess == 0 && passSuccessCount == 0) break; // 雙雙收斂才提早跳出
        }

        Abc_NtkLevel(pNtk_);
        ComputeTimingAnalysis(vArrivalTimes_, vRequiredTimes_, vSlack_, globalCriticalDelay_);
        InitSimulation();
    }

    if (fChangedOverall) {
        Abc_Print(1, "[IWLS2027-Stage2] Bounded ODC + RAR Optimization Finished! Total improvements: %d\n", totalSuccessCount);
    } else {
        Abc_Print(1, "[IWLS2027-Stage2] No beneficial ODC substitutions found under current constraints.\n");
    }

    return fChangedOverall;
}