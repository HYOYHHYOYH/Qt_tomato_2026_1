#include "Qttomato.h"
#include <QtWidgets/QApplication>

int main(int argc, char *argv[])
{
    //QCoreApplication::setAttribute(Qt::AA_EnableHighDpiScaling);  //启用 Qt 的高 DPI 缩放支持
    QApplication a(argc, argv);
    Qttomato w;
    w.show();
    return a.exec();
}
