//
// Created by RM UI Designer
//

#include "ui_Main_HighFreq_0.h"

#define FRAME_ID 1
#define GROUP_ID 2
#define START_ID 0
#define OBJ_NUM 7
#define FRAME_OBJ_NUM 7

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_Main_HighFreq_0;
ui_interface_rect_t *ui_Main_HighFreq_ArmorFront = (ui_interface_rect_t *)&(ui_Main_HighFreq_0.data[0]);
// ui_interface_round_t *ui_Main_HighFreq_ArmorBack = (ui_interface_round_t *)&(ui_Main_HighFreq_0.data[1]);
ui_interface_round_t *ui_Main_HighFreq_ArmorLeft = (ui_interface_round_t *)&(ui_Main_HighFreq_0.data[1]);
ui_interface_round_t *ui_Main_HighFreq_ArmorRight = (ui_interface_round_t *)&(ui_Main_HighFreq_0.data[2]);
ui_interface_round_t *ui_Main_HighFreq_VisionTarget = (ui_interface_round_t *)&(ui_Main_HighFreq_0.data[3]);
ui_interface_arc_t *ui_Main_HighFreq_Energy = (ui_interface_arc_t *)&(ui_Main_HighFreq_0.data[4]);
ui_interface_arc_t *ui_Main_HighFreq_Ammo = (ui_interface_arc_t *)&(ui_Main_HighFreq_0.data[5]);
ui_interface_round_t *ui_Main_HighFreq_IndicatorFriction = (ui_interface_round_t *)&(ui_Main_HighFreq_0.data[6]);

void _ui_init_Main_HighFreq_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_HighFreq_0.data[i].figure_name[0] = FRAME_ID;
        ui_Main_HighFreq_0.data[i].figure_name[1] = GROUP_ID;
        ui_Main_HighFreq_0.data[i].figure_name[2] = i + START_ID;
        ui_Main_HighFreq_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_Main_HighFreq_0.data[i].operate_tpyel = 0;
    }

    ui_Main_HighFreq_ArmorFront->figure_tpye = 1;
    ui_Main_HighFreq_ArmorFront->layer = 1;
    ui_Main_HighFreq_ArmorFront->start_x = 1650;
    ui_Main_HighFreq_ArmorFront->start_y = 750;
    ui_Main_HighFreq_ArmorFront->color = 2;
    ui_Main_HighFreq_ArmorFront->width = 5;
    ui_Main_HighFreq_ArmorFront->end_x = 1680;
    ui_Main_HighFreq_ArmorFront->end_y = 780;

    // ui_Main_HighFreq_ArmorBack->figure_tpye = 2;
    // ui_Main_HighFreq_ArmorBack->layer = 1;
    // ui_Main_HighFreq_ArmorBack->r = 15;
    // ui_Main_HighFreq_ArmorBack->start_x = 1665;
    // ui_Main_HighFreq_ArmorBack->start_y = 625;
    // ui_Main_HighFreq_ArmorBack->color = 2;
    // ui_Main_HighFreq_ArmorBack->width = 5;

    ui_Main_HighFreq_ArmorLeft->figure_tpye = 2;
    ui_Main_HighFreq_ArmorLeft->layer = 1;
    ui_Main_HighFreq_ArmorLeft->r = 15;
    ui_Main_HighFreq_ArmorLeft->start_x = 1595;
    ui_Main_HighFreq_ArmorLeft->start_y = 695;
    ui_Main_HighFreq_ArmorLeft->color = 2;
    ui_Main_HighFreq_ArmorLeft->width = 5;

    ui_Main_HighFreq_ArmorRight->figure_tpye = 2;
    ui_Main_HighFreq_ArmorRight->layer = 1;
    ui_Main_HighFreq_ArmorRight->r = 15;
    ui_Main_HighFreq_ArmorRight->start_x = 1735;
    ui_Main_HighFreq_ArmorRight->start_y = 695;
    ui_Main_HighFreq_ArmorRight->color = 2;
    ui_Main_HighFreq_ArmorRight->width = 5;

    ui_Main_HighFreq_VisionTarget->figure_tpye = 2;
    ui_Main_HighFreq_VisionTarget->layer = 1;
    ui_Main_HighFreq_VisionTarget->r = 10;
    ui_Main_HighFreq_VisionTarget->start_x = 960;
    ui_Main_HighFreq_VisionTarget->start_y = 490;
    ui_Main_HighFreq_VisionTarget->color = 1;
    ui_Main_HighFreq_VisionTarget->width = 2;

    ui_Main_HighFreq_Energy->figure_tpye = 4;
    ui_Main_HighFreq_Energy->layer = 1;
    ui_Main_HighFreq_Energy->rx = 300;
    ui_Main_HighFreq_Energy->ry = 275;
    ui_Main_HighFreq_Energy->start_x = 960;
    ui_Main_HighFreq_Energy->start_y = 540;
    ui_Main_HighFreq_Energy->color = 8;
    ui_Main_HighFreq_Energy->width = 12;
    ui_Main_HighFreq_Energy->start_angle = 310;
    ui_Main_HighFreq_Energy->end_angle = 50;

    ui_Main_HighFreq_Ammo->figure_tpye = 4;
    ui_Main_HighFreq_Ammo->layer = 1;
    ui_Main_HighFreq_Ammo->rx = 350;
    ui_Main_HighFreq_Ammo->ry = 300;
    ui_Main_HighFreq_Ammo->start_x = 960;
    ui_Main_HighFreq_Ammo->start_y = 540;
    ui_Main_HighFreq_Ammo->color = 8;
    ui_Main_HighFreq_Ammo->width = 8;
    ui_Main_HighFreq_Ammo->start_angle = 70;
    ui_Main_HighFreq_Ammo->end_angle = 110;

    ui_Main_HighFreq_IndicatorFriction->figure_tpye = 2;
    ui_Main_HighFreq_IndicatorFriction->layer = 1;
    ui_Main_HighFreq_IndicatorFriction->r = 15;
    ui_Main_HighFreq_IndicatorFriction->start_x = 920;
    ui_Main_HighFreq_IndicatorFriction->start_y = 210;
    ui_Main_HighFreq_IndicatorFriction->color = 1;
    ui_Main_HighFreq_IndicatorFriction->width = 10;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_HighFreq_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_HighFreq_0, sizeof(ui_Main_HighFreq_0));
}

void _ui_update_Main_HighFreq_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_HighFreq_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_HighFreq_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_HighFreq_0, sizeof(ui_Main_HighFreq_0));
}

void _ui_remove_Main_HighFreq_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_HighFreq_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_HighFreq_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_HighFreq_0, sizeof(ui_Main_HighFreq_0));
}
