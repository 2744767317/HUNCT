#ifndef NATIVEFILEPATH_H
#define NATIVEFILEPATH_H

#include <string>

/*
 * 将 UTF-8 路径转换为当前平台上 ITK/RTK 等窄字符 API 可识别的路径。
 * Windows 下优先使用 8.3 短路径 + 系统本地编码，避免中文路径导致 ImageIO 无法打开文件。
 */
namespace NativeFilePath
{
std::string forItk(const std::string& utf8Path);
}

#endif // NATIVEFILEPATH_H
