#ifndef MHAHEADER_H
#define MHAHEADER_H

#include <QString>

// 从 MetaImage(.mha) 文本头读取 DimSize（仅解析 LOCAL 单文件头）。
bool readMhaDimSize(const QString& filePath, int& width, int& height);

#endif // MHAHEADER_H
