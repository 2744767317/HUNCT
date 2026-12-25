#pragma once

/*
 * MPR 三正交视图共用的切面方向定义。
 *
 * 这个枚举会在 MprSliceView、MprVolumeView 以及主界面联动逻辑之间传递，
 * 用来说明当前二维切片是从三维体数据的哪个方向截取出来的。
 *
 * 坐标约定：
 * - Axial    : 横断面，固定 Z，显示 X-Y 平面；
 * - Coronal  : 冠状面，固定 Y，显示 X-Z 平面；
 * - Sagittal : 矢状面，固定 X，显示 Y-Z 平面。
 *
 * 后续如果调整体数据轴顺序，需要同步检查这里的含义以及各视图中的索引换算。
 */
enum class SliceOrientation
{
    Axial = 0,
    Coronal,
    Sagittal
};
