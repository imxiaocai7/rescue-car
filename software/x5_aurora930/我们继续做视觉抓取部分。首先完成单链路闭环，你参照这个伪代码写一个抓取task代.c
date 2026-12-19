我们继续做视觉抓取部分。首先完成单链路闭环，你参照这个伪代码写一个抓取task代码接口与相应的api，然后控制台添加一个代码窗口，让我自己在控制台写入抓取任务代码。c++语法。

#define ORANGE 0
#define BLUE 1
#define GREEN 2
#define BLACK 3

void move_point(前后,左右);    //正负表前后、左右，闭环运动，左右填入相应度数代表转过指定角度，前后填入指定位移单位cm,同时有前后左右就先转向再前后
void motor(左,右);       //直接给左右电机相应的转速指令，前转为正后转为负，注意左右区别
void search_item(&物块id,&物块类别，&物块识别框中心点x，&物块识别框中心点y); //&表示把输出结果填入对应变量，我应该没记错吧//返回视野内最近的物块。第二次请求时id+1，返回第二近的物块，以此类推//中心点x,y代表识别框中心点在画面上的相对坐标，左上为0
void ()
void delay(时间);        //单位毫秒

struct search_item
{
    int id;
    int color;  //参考宏定义
    double x,y;    //后续接入实际坐标
}item_list[100];
while(1)
{
    search_item(item_list[0]...,);\
    double err=item_list[0].x-0.5*screen_x;
    motor(pid(err),-pid(err));
    
}

