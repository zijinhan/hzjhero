//
// Created by RM UI Designer
//

#include "ui_Main_Body_0.h"

#define FRAME_ID 1
#define GROUP_ID 7
#define START_ID 0
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_Main_Body_0;
ui_interface_line_t *ui_Main_Body_LineCarLeft = (ui_interface_line_t *)&(ui_Main_Body_0.data[0]);
ui_interface_line_t *ui_Main_Body_LineCarRight = (ui_interface_line_t *)&(ui_Main_Body_0.data[1]);

void _ui_init_Main_Body_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_Body_0.data[i].figure_name[0] = FRAME_ID;
        ui_Main_Body_0.data[i].figure_name[1] = GROUP_ID;
        ui_Main_Body_0.data[i].figure_name[2] = i + START_ID;
        ui_Main_Body_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_Main_Body_0.data[i].operate_tpyel = 0;
    }

    ui_Main_Body_LineCarLeft->figure_tpye = 0;
    ui_Main_Body_LineCarLeft->layer = 0;
    ui_Main_Body_LineCarLeft->start_x = 590;
    ui_Main_Body_LineCarLeft->start_y = 0;
    ui_Main_Body_LineCarLeft->end_x = 780;
    ui_Main_Body_LineCarLeft->end_y = 270;
    ui_Main_Body_LineCarLeft->color = 0;
    ui_Main_Body_LineCarLeft->width = 2;

    ui_Main_Body_LineCarRight->figure_tpye = 0;
    ui_Main_Body_LineCarRight->layer = 0;
    ui_Main_Body_LineCarRight->start_x = 1340;
    ui_Main_Body_LineCarRight->start_y = 0;
    ui_Main_Body_LineCarRight->end_x = 1150;
    ui_Main_Body_LineCarRight->end_y = 270;
    ui_Main_Body_LineCarRight->color = 0;
    ui_Main_Body_LineCarRight->width = 2;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_Body_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_Body_0, sizeof(ui_Main_Body_0));
}

void _ui_update_Main_Body_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_Body_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_Body_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_Body_0, sizeof(ui_Main_Body_0));
}

void _ui_remove_Main_Body_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_Body_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_Body_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_Body_0, sizeof(ui_Main_Body_0));
}
