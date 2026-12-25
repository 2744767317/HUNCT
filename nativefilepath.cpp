#include "nativefilepath.h"

#include <QDir>
#include <QString>

#include <cctype>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace
{
#ifdef _WIN32
QString toShortPath(const QString& longPath)
{
    wchar_t shortPathBuffer[MAX_PATH] = {0};
    const DWORD result = GetShortPathNameW(reinterpret_cast<LPCWSTR>(longPath.utf16()),
                                           shortPathBuffer,
                                           MAX_PATH);
    if (result == 0 || result >= MAX_PATH)
        return longPath;
    return QString::fromWCharArray(shortPathBuffer);
}
#endif
}

namespace
{
bool containsNonAscii(const QString& path)
{
    for (const QChar ch : path)
    {
        if (ch.unicode() > 127)
            return true;
    }
    return false;
}

std::string lowercaseExtension(std::string path)
{
    const auto dot = path.find_last_of('.');
    if (dot == std::string::npos)
        return path;

    for (size_t i = dot + 1; i < path.size(); ++i)
    {
        path[i] = static_cast<char>(std::tolower(static_cast<unsigned char>(path[i])));
    }
    return path;
}
}

namespace NativeFilePath
{

std::string forItk(const std::string& utf8Path)
{
    if (utf8Path.empty())
        return utf8Path;

    const QString qPath = QString::fromUtf8(utf8Path.c_str());

#ifdef _WIN32
    // 纯英文路径用长路径 + 本地编码；仅含中文等非 ASCII 时才转 8.3 短路径。
    // 短路径会把扩展名变成 .MHA（如 PROJ_0~1.MHA），易导致 ITK ImageIOFactory 匹配失败。
    const QString nativePath = containsNonAscii(qPath)
        ? toShortPath(qPath)
        : QDir::toNativeSeparators(qPath);
    return lowercaseExtension(nativePath.toLocal8Bit().constData());
#else
    return lowercaseExtension(qPath.toUtf8().constData());
#endif
}

}
