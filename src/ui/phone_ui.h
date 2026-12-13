#pragma once

#include <array>
#include <deque>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "game/order.h"
#include "game/scoring.h"
#include "core/input.h"
#include "gfx/texture.h"
#include "ride/city_gen.h"

namespace ui {

// T028：只读显示快照；手机不能向物理、订单或 PRNG 写回任何状态。
enum class PhonePage { Navigation, Order, Messages, Income, Detail };
enum class PhoneEvent { Crash, Walking, Foot, Police, Fine, Late, Delivered, Canceled };
struct PhoneRect {
    float x = 0, y = 0, w = 0, h = 0;
};
struct PhoneLayout {
    PhoneRect device, screen, status, body, map, info, tabs;
    float scale = 1;
    bool compact = false;
};
PhoneLayout phoneLayout(float x, float y, float width, float height, float inset = 6);

// 北向上：世界 (x,z) 直接映成屏幕 (右,下)。地图与 3D 城市共用数据，不重新寻路。
glm::dvec2 phoneMapPoint(glm::dvec2 world, glm::dvec2 center, double spanM, const PhoneRect& map);
glm::dvec2 phoneMapEdge(glm::dvec2 screenPoint, const PhoneRect& map, double inset);
glm::dvec2 phoneHeading(double heading);
std::string phoneStreetName(int index, bool vertical);
std::string phoneDestinationLabel(const ride::CityLayout& city, glm::dvec2 destination);

struct PhoneNotice {
    PhoneEvent event = PhoneEvent::Crash;
    std::string text;
    double born = 0, expires = 0;
};
class PhoneNotices {
public:
    // 同种尚未过期的通知更新内容，不不断延长寿命。超过两条时移走最旧的。
    void push(PhoneEvent event, std::string text, double now, double duration);
    void expire(double now);
    void clear();
    const std::deque<PhoneNotice>& visible() const { return m_visible; }
    const std::deque<PhoneNotice>& history() const { return m_history; }
private:
    std::deque<PhoneNotice> m_visible, m_history;
};

struct PhoneObservation {
    bool crash = false, walking = false, foot = false, police = false, late = false;
    int fines = 0;
    int phase = 0;  // Session::Phase，避免手机依赖 Session 的可变对象
    bool canceled = false;
    double fineYuan = 0;
};
class PhoneState {
public:
    PhonePage page = PhonePage::Navigation;  // 仅鼠标改变此显示状态，不进回放
    PhoneNotices notices;
    gfx::Texture2D art;
    bool triedArt = false;
    core::KeyBits pending = 0;
    core::KeyBits takeKeys();
    void reset();
    void observe(const PhoneObservation& sample, double now, double duration);
private:
    PhoneObservation m_previous;
};

struct PhoneData {
    const ride::CityLayout* city = nullptr;
    const std::vector<glm::dvec2>* route = nullptr;
    glm::dvec2 player{0}, destination{0};
    double heading = 0, now = 0;
    double remainingM = 0, routeM = 0, turnM = 0, leftS = 0, limitS = 0, cardS = 0;
    double policeM = -1, income = 0, fineYuan = 0;
    game::Turn turn = game::Turn::Straight;
    int order = 1, orders = 3, phase = 0, fines = 0, completed = 0;
    bool canceled = false, crash = false, walking = false, foot = false;
    std::string food, destinationLabel;
    std::array<double, 3> orderIncome{};
    int settlePhase = 0;
    double cardDuration = 0, settleElapsed = 0, lineDelay = 0, baseFee = 0, totalFines = 0;
    float opening = 0;
    bool run = false, finished = false;
    game::SessionResult result;
    game::OrderScore score;
    game::RunScore totals;
    std::string review;
    std::array<double, 3> integrity{};
    std::array<std::string, 3> meals{};
};

// 同一张票据的抬升量、地图让位量、评分出现进度、换单入场量。
struct PhoneMotion { float lift = 0, reveal = 0, score = 0, enter = 1; };
PhoneMotion phoneMotion(const PhoneData& data);

void registerPhoneTuning();
void drawPhone(const PhoneData& data, PhoneState& state, const PhoneRect& bounds);

}  // namespace ui
