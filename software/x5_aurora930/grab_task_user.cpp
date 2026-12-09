// 用 VS Code 编辑并保存。在控制台选择本文件后运行。
// 默认只对准目标。推进距离和夹爪动作按实物调试后加入。
void task() {
    int id = 0;
    int color;
    double x;
    double y;
    while (1) {
        search_item(id, color, x, y, 0);
        double error = x - 0.5 * screen_x;

        double rpm = 0.05 * -pid(error);
        motor(rpm, -rpm);
        delay(50);
        motor(0,0);
        delay(800);
    }
    motor(0, 0);
}
