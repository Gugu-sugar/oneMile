#include "game/scenes/street_profile.h"
#include <glad/gl.h>
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>

namespace game::street {
void Sample::add(const Sample& b) {
    cpu+=b.cpu; gpu+=b.gpu; draws+=b.draws; tris+=b.tris; leaves+=b.leaves;
}
int window(long long step) {
    if(step>=2590 && step<=2790) return 0;
    return step>=3510 && step<=4100 ? 1 : -1;
}
double percentile(std::vector<double> values,double fraction) {
    if(values.empty()) return 0;
    std::sort(values.begin(),values.end());
    const double x=std::clamp(fraction,0.,1.)*double(values.size()-1);
    return std::lerp(values[size_t(x)],values[size_t(std::ceil(x))],x-std::floor(x));
}
// 必须逐帧相加后再算分位数。Scene 为外层区间，不能再加进任何内部合计。
void totals(Row& row) {
    row[MainTotal]=row[Ground];
    row[ShadowTotal]={};
    for(int i=0;i<ShadowBegin;++i) {
        row[MainTotal].add(row[i]);
        row[ShadowTotal].add(row[i+ShadowBegin]);
    }
    row[PartsTotal]=row[MainTotal];
    row[PartsTotal].add(row[ShadowTotal]);
    row[PartsTotal].add(row[BoxGround]);
}
bool Coverage::accept(int expected,int received,bool duplicate) {
    if(duplicate || expected!=received || expected==0) { ++invalid; return false; }
    pairs+=received;
    return true;
}
Profile::Profile(int width,int height) {
    std::fprintf(stderr,"[INFO] T029d %d x %d %s / %s\n",width,height,
        reinterpret_cast<const char*>(glGetString(GL_RENDERER)),reinterpret_cast<const char*>(glGetString(GL_VERSION)));
    for(auto& s:m_ring) glGenQueries(GLsizei(s.ids.size()),s.ids.data());
}
void Profile::beginFrame(long long step) {
    const auto now=Clock::now();
    // 相邻 render 入口间隔包含物理、交换和等待，单列报告。最后一帧没有后继时缺一个间隔。
    if(m_previous>=0) m_data[m_previous].intervals.push_back(std::chrono::duration<double,std::milli>(now-m_last).count());
    m_last=now;
    m_previous=window(step);
    if(m_previous<0) return;
    auto& slot=m_ring[m_pos++%m_ring.size()];
    auto& stats=m_data[m_previous].coverage;
    ++stats.submitted;
    if(!collect(slot,false)) { ++stats.missed; return; }
    slot.zone=m_previous;
    slot.row={};
    slot.opened=slot.closed=0;
    slot.duplicate=false;
    m_active=&slot;
    start(Scene);
}
void Profile::finishFrame() {
    stop(Scene);
    m_active=nullptr;
}
void Profile::start(Section group,bool shadow) {
    if(!m_active) return;
    auto& s=*m_active;
    const int i=int(group)+(shadow?int(ShadowBegin):0);
    if(s.opened&(1u<<i)) { s.duplicate=true; return; }
    s.opened|=1u<<i;
    glQueryCounter(s.ids[2*i],GL_TIMESTAMP);
    s.starts[i]=Clock::now();
}
void Profile::stop(Section group,bool shadow,Sample work) {
    if(!m_active) return;
    auto& s=*m_active;
    const int i=int(group)+(shadow?int(ShadowBegin):0);
    if(!(s.opened&(1u<<i)) || (s.closed&(1u<<i))) { s.duplicate=true; return; }
    work.cpu=std::chrono::duration<double,std::micro>(Clock::now()-s.starts[i]).count();
    glQueryCounter(s.ids[2*i+1],GL_TIMESTAMP);
    s.closed|=1u<<i;
    s.row[i]=work;
}
Sample Profile::work(const gfx::InstancedMesh& mesh) {
    return {0,0,mesh.instanceCount()>0?1:0,mesh.instanceCount()*(mesh.indexCount()/3),0};
}
void Profile::stopMesh(Section group,bool shadow,const gfx::InstancedMesh& mesh) {
    stop(group,shadow,work(mesh));
}
bool Profile::collect(Slot& s,bool drain) {
    if(s.zone<0) return true;
    // Scene 的结束时间戳最后发出。运行时仅当它可读才取结果，退出时回收最后一批。
    if(!drain) {
        GLint ready=0;
        glGetQueryObjectiv(s.ids[2*Scene+1],GL_QUERY_RESULT_AVAILABLE,&ready);
        if(!ready) return false;
    }
    auto& batch=m_data[s.zone];
    s.zone=-1;
    for(int i=0;i<=Scene;++i) if(s.closed&(1u<<i)) {
        GLuint64 a=0,b=0;
        glGetQueryObjectui64v(s.ids[2*i],GL_QUERY_RESULT,&a);
        glGetQueryObjectui64v(s.ids[2*i+1],GL_QUERY_RESULT,&b);
        if(b<a) s.duplicate=true;
        else s.row[i].gpu=double(b-a)*.001;
    }
    if(batch.coverage.accept(std::popcount(s.opened),std::popcount(s.closed),s.duplicate)) {
        totals(s.row);
        batch.frames.push_back(s.row);
    }
    return true;
}
Profile::~Profile() {
    for(auto& s:m_ring) {
        collect(s,true);
        glDeleteQueries(GLsizei(s.ids.size()),s.ids.data());
    }
    static constexpr const char* names[]={"build","trim","shop","soil","trees","road",
        "sBuild","sTrim","sShop","sSoil","sTrees","sRoad","ground","boxGround","scene","main","shadow","parts"};
    static_assert(std::size(names)==Count);
    for(int z=0;z<2;++z) {
        auto& batch=m_data[z];
        const auto& c=batch.coverage;
        if(!c.submitted) continue;
        const auto& dt=batch.intervals;
        std::fprintf(stderr,"[INFO] T029d Z%d frames=%zu/%d missed=%d invalid=%d pairs=%d intervals=%zu ms=%.4f/%.4f slow=%d\n",
            z,batch.frames.size(),c.submitted,c.missed,c.invalid,c.pairs,dt.size(),percentile(dt,.5),percentile(dt,.95),
            int(std::count_if(dt.begin(),dt.end(),[](double v){return v>1000./60.;})));
        for(int i=0;i<Count;++i) {
            std::vector<double> cpu,gpu,draws,tris,bytes;
            for(auto& row:batch.frames) {
                const auto& r=row[i];
                cpu.push_back(r.cpu); gpu.push_back(r.gpu); draws.push_back(r.draws);
                tris.push_back(r.tris); bytes.push_back(double(r.leaves)*sizeof(gfx::InstanceData));
            }
            std::fprintf(stderr,"[INFO] T029d Z%d %s cpu_us=%.3f/%.3f gpu_us=%.3f/%.3f draws=%.0f/%.0f tris=%.0f/%.0f leaf_B=%.0f/%.0f\n",
                z,names[i],percentile(cpu,.5),percentile(cpu,.95),percentile(gpu,.5),percentile(gpu,.95),
                percentile(draws,.5),percentile(draws,.95),percentile(tris,.5),percentile(tris,.95),
                percentile(bytes,.5),percentile(bytes,.95));
        }
    }
}
} // namespace game::street
