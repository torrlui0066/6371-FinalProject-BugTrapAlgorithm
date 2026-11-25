#ifndef CPFA_LOOP_H
#define CPFA_LOOP_H

#include <argos3/core/simulator/loop_functions.h>
#include <argos3/core/utility/math/vector2.h>
#include <set>
#include <utility>
#include <vector>

using namespace argos;
using namespace std;

class CCPFALoop : public CLoopFunctions {
    public:
        using GridCell = pair<int, int>;

        CCPFALoop();
        virtual ~CCPFALoop() {}

        virtual void Init(TConfigurationNode& t_node);
        virtual void Reset();
        virtual void PostStep();
        virtual void Destroy() {}

        GridCell WorldToGrid(const CVector2& c_pos) const;
        CVector2 GridToWorld(const GridCell& t_cell) const;
        bool IsAtBase(const CVector2& c_pos) const;
        bool IsAtMine(const CVector2& c_pos) const;
        void UploadVisitedCells(const vector<GridCell>& t_visited_cells);
        const set<GridCell>& GetSharedBaseMap() const { return m_tSharedBaseMap; }
        const CVector2& GetBasePosition() const { return m_cBasePos; }
        Real GetBaseRadius() const { return m_fBaseRadius; }
        const vector<CVector2>& GetMinePositions() const { return m_vecMinePositions; }
        Real GetMineRadius() const { return m_fMineRadius; }

    private:
        static const int GRID_SIZE = 50;
        static const int MAX_ROBOT_MEMORY = 15;
        Real m_fCellSize;

        CVector2 m_cBasePos;
        Real m_fBaseRadius;
        vector<CVector2> m_vecMinePositions;
        Real m_fMineRadius;

        set<GridCell> m_tSharedBaseMap;
};

#endif