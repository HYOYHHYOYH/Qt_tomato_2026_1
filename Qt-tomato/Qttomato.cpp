#include "Qttomato.h"

Qttomato::Qttomato(QWidget* parent)
	: QMainWindow(parent)
{
	ui.setupUi(this);
	ui.pushButton_Enter->setShortcut(Qt::Key_Return);  //设置快捷键，按回车确认
	//连接按钮和槽函数
	connect(ui.pushButton_Enter, &QPushButton::clicked, this, &Qttomato::Login);
	connect(ui.pushButton_LogOut, &QPushButton::clicked, this, &Qttomato::Logout);
}

Qttomato::~Qttomato()
{
}

//登录窗口
void Qttomato::Login()
{
	Qttomato::Checkword();
}

//退出窗口
void Qttomato::Logout()
{
	QApplication::quit();  //退出整个程序
}

//登陆验证
void Qttomato::Checkword()
{
	QString user_name;
	QString pass_word;

	//获取输入
	user_name = ui.username_edit->text();
	pass_word = ui.password_edit->text();

	if (user_name == "admin" && pass_word == "1")
	{
		QtDialog* Dialog;
		Dialog = new QtDialog;
		this->close();
		Dialog->show();

	}
	else
	{
		QMessageBox::warning(this, QStringLiteral("登录失败"), QStringLiteral("用户名或密码错误"));
	}

}