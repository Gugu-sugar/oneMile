#pragma once
#include <array>
#include <chrono>
#include <vector>
#include "gfx/instancing.h"

namespace game::street {
// 主视图和阴影有六组对应的实例批次。地面在骑行视角和箱外背景各画一次。
enum Section { Buildings, Trim, Shop, Soil, Trees, Road, ShadowBegin,
               Ground=2*ShadowBegin, BoxGround, Scene, MainTotal, ShadowTotal, PartsTotal, Count };
struct Sample {
    double cpu=0, gpu=0;
    int draws=0, tris=0, leaves=0;
    void add(const Sample& b);
};
using Row=std::array<Sample,Count>;
int window(long long step);
double percentile(std::vector<double> values, double fraction);
void totals(Row& row);
struct Coverage {
    int submitted=0, missed=0, invalid=0, pairs=0;
    bool accept(int expected,int received,bool duplicate);
};

class Profile {
public:
    Profile(int width,int height);
    ~Profile();
    Profile(const Profile&)=delete;
    Profile& operator=(const Profile&)=delete;
    void beginFrame(long long step);
    void finishFrame();
    void start(Section group,bool shadow=false);
    void stop(Section group,bool shadow=false,Sample work={});
    void stopMesh(Section group,bool shadow,const gfx::InstancedMesh& mesh);
    static Sample work(const gfx::InstancedMesh& mesh);
private:
    using Clock=std::chrono::steady_clock;
    struct Slot {
        std::array<unsigned,2*(Scene+1)> ids{};
        std::array<Clock::time_point,Scene+1> starts{};
        unsigned opened=0, closed=0;
        bool duplicate=false;
        int zone=-1;
        Row row{};
    };
    std::array<Slot,16> m_ring{};
    size_t m_pos=0;
    Slot* m_active=nullptr;
    Clock::time_point m_last{};
    int m_previous=-1;
    struct Batch {
        Coverage coverage;
        std::vector<Row> frames;
        std::vector<double> intervals;
    };
    Batch m_data[2];
    bool collect(Slot& slot,bool drain);
};
} // namespace game::street
