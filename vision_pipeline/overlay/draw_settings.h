#ifndef DRAW_SETTINGS_H
#define DRAW_SETTINGS_H

void draw_model_export();
void ModelExport_Shutdown();
void draw_input_device();
void Overlay_UpdateEsp32Settings();
void draw_buttons();
void draw_overlay();
void draw_system();
void draw_stats();
void draw_debug();
void draw_ally_panel();
enum class AllyPage { All, Tracking, NeuralNetwork, Capture, Visuals, InputDevice, Settings, Graph };
void draw_ally_page(AllyPage page);
void AllyPanel_LeavePreview();

#endif // DRAW_SETTINGS_H
