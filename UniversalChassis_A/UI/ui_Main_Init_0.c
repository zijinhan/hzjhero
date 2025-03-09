//
// Created by RM UI Designer
//

#include "ui_Main_Init_0.h"

#define FRAME_ID 1
#define GROUP_ID 1
#define START_ID 0
#define OBJ_NUM 1
#define FRAME_OBJ_NUM 1

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_Main_Init_0;
ui_interface_rect_t *ui_Main_Init_Self = (ui_interface_rect_t *)&(ui_Main_Init_0.data[0]);

void _ui_init_Main_Init_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_Init_0.data[i].figure_name[0] = FRAME_ID;
        ui_Main_Init_0.data[i].figure_name[1] = GROUP_ID;
        ui_Main_Init_0.data[i].figure_name[2] = i + START_ID;
        ui_Main_Init_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_Main_Init_0.data[i].operate_tpyel = 0;
    }

    ui_Main_Init_Self->figure_tpye = 1;
    ui_Main_Init_Self->layer = 0;
    ui_Main_Init_Self->start_x = 1650;
    ui_Main_Init_Self->start_y = 680;
    ui_Main_Init_Self->color = 0;
    ui_Main_Init_Self->width = 5;
    ui_Main_Init_Self->end_x = 1680;
    ui_Main_Init_Self->end_y = 710;

    // ui_Main_Init_AimingCenter->figure_tpye = 2;
    // ui_Main_Init_AimingCenter->layer = 0;
    // ui_Main_Init_AimingCenter->r = 2;
    // ui_Main_Init_AimingCenter->start_x = 960;
    // ui_Main_Init_AimingCenter->start_y = 490;
    // ui_Main_Init_AimingCenter->color = 4;
    // ui_Main_Init_AimingCenter->width = 2;

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_Init_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_Init_0, sizeof(ui_Main_Init_0));
}

void _ui_update_Main_Init_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_Init_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_Init_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_Init_0, sizeof(ui_Main_Init_0));
}

void _ui_remove_Main_Init_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_Init_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_Init_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_Init_0, sizeof(ui_Main_Init_0));
}
