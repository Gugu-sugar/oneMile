#pragma once

namespace box {

// T026 箱子里的餐品（按位）。旧场景的箱子是 kFoodLegacy（汤 + 薯条；可乐杯、塑料盒、盘子只是空容器）。
// 一局三单（D094–D096）：开局 kFoodAll，每送完一单拿走那一单的容器和里面的东西
enum FoodBits : int {
    kFoodFries = 1 << 0,     // 薯条桶 + 薯条（固体）
    kFoodSoup = 1 << 1,      // 汤碗 + 汤（液体）
    kFoodCola = 1 << 2,      // 可乐杯 + 可乐（液体，有盖，吸管孔漏）
    kFoodDumpling = 1 << 3,  // 小盘子 + 煎饺（固体）
    kFoodTub = 1 << 4,       // 塑料盒 + 酸辣粉（液体，有盖，盖缝渗）
    kFoodLegacy = kFoodFries | kFoodSoup,
    kFoodAll = kFoodFries | kFoodSoup | kFoodCola | kFoodDumpling | kFoodTub,
};

}  // namespace box
