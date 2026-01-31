#pragma once

#include <QtWidgets/QMainWindow>
#include "ui_Qttomato.h"
#include <QMessageBox>
#include "QtDialog.h"


class Qttomato : public QMainWindow
{
    Q_OBJECT

public:
    Qttomato(QWidget *parent = nullptr);
    ~Qttomato();

private:
    Ui::QttomatoClass ui;


// “slots:” 关键字用于声明一组槽函数 
private slots:  //private slots: 说明这些槽函数是“私有的”，只有类内部（或友元）可以直接调用；信号依然可以触发它们

    void Checkword();  //登陆验证

    void Login();  //登录窗口

    void Logout();  //退出窗口

};
