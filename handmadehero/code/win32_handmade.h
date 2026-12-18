#ifndef WIN32_HANDMADE_H
#define WIN32_HANDMADE_H

struct win32_off_screen_buffer
{
    BITMAPINFO Info;
    void *Memory;
    int Width;
    int Height;
    int Pitch;
    int BytesPerPixel;
};

struct win32_window_dimension
{
    int Width;
    int Height;
};

#endif
