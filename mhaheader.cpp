#include "mhaheader.h"

#include <QFile>
#include <QString>

bool readMhaDimSize(const QString& filePath, int& width, int& height)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
        return false;

    while (!file.atEnd())
    {
        const QByteArray line = file.readLine().trimmed();
        if (!line.startsWith("DimSize"))
            continue;

        const int eq = line.indexOf('=');
        if (eq < 0)
            return false;

        const QStringList parts =
            QString::fromLatin1(line.mid(eq + 1).trimmed())
                .split(QLatin1Char(' '), Qt::SkipEmptyParts);
        if (parts.size() < 2)
            return false;

        bool okW = false;
        bool okH = false;
        width = parts[0].toInt(&okW);
        height = parts[1].toInt(&okH);
        return okW && okH && width > 0 && height > 0;
    }

    return false;
}
