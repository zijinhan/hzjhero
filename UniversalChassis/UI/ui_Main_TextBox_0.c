//
// Created by RM UI Designer
//

#include "ui_Main_TextBox_0.h"
#include "string.h"

#define FRAME_ID 1
#define GROUP_ID 3
#define START_ID 0

ui_string_frame_t ui_Main_TextBox_0;

ui_interface_string_t* ui_Main_TextBox_TextBox = &ui_Main_TextBox_0.option;

void _ui_init_Main_TextBox_0() {
    ui_Main_TextBox_0.option.figure_name[0] = FRAME_ID;
    ui_Main_TextBox_0.option.figure_name[1] = GROUP_ID;
    ui_Main_TextBox_0.option.figure_name[2] = START_ID;
    ui_Main_TextBox_0.option.operate_tpyel = 1;
    ui_Main_TextBox_0.option.figure_tpye = 7;
    ui_Main_TextBox_0.option.layer = 2;
    ui_Main_TextBox_0.option.font_size = 30;
    ui_Main_TextBox_0.option.start_x = 940;
    ui_Main_TextBox_0.option.start_y = 170;
    ui_Main_TextBox_0.option.color = 0;
    ui_Main_TextBox_0.option.str_length = 3;
    ui_Main_TextBox_0.option.width = 3;
    strcpy(ui_Main_TextBox_TextBox->string, "BOX");

    ui_proc_string_frame(&ui_Main_TextBox_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_TextBox_0, sizeof(ui_Main_TextBox_0));
}

void _ui_update_Main_TextBox_0() {
    ui_Main_TextBox_0.option.operate_tpyel = 2;

    ui_proc_string_frame(&ui_Main_TextBox_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_TextBox_0, sizeof(ui_Main_TextBox_0));
}

void _ui_remove_Main_TextBox_0() {
    ui_Main_TextBox_0.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_Main_TextBox_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_TextBox_0, sizeof(ui_Main_TextBox_0));
}
