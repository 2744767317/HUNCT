#include "mainwindow.h"

#include "itkioregistry.h"

#include <QApplication>
#include <QCoreApplication>
#include <QDir>

int main(int argc, char *argv[])
{
    /*
     * 程序入口保持很薄：
     * QApplication 负责 Qt GUI 事件循环，MainWindow 负责所有硬件线程、采集、重建和可视化调度。
     */
    QApplication a(argc, argv);
    HnuctEnsureItkImageIORegistered();
    /*
     * MCC6 厂商 DLL 常从「当前工作目录」读取 SystemPara.xml（及 SysUnit.xml）。
     * Qt Creator 启动时 CWD 往往是构建目录，与 exe 所在目录一致以便找到配置文件。
     */
    QDir::setCurrent(QCoreApplication::applicationDirPath());
    a.setStyle(QStringLiteral("Fusion"));
    a.setApplicationName(QStringLiteral("湖南大学微焦点工业CT"));

    // 主窗口统一负责各个硬件线程与页面状态的调度；其类布局变化时入口对象必须同步重编。
    MainWindow w;
    w.show();

    // 进入主事件循环，直到用户退出程序。
    return a.exec();
}
