#ifndef GUI_H
#define GUI_H

/* Build the GTK4 window and run the GTK main loop.
 * Blocks until the Quit button is pressed, then returns. */
void gui_init(int argc, char *argv[]);

#endif /* GUI_H */