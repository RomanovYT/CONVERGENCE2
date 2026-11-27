package org.firstinspires.ftc.teamcode.AI;
import android.graphics.Bitmap;
public class AndroidTensorLoader {
    public static Tensor bitmapToTensor(Bitmap bitmap) {
        if (bitmap == null) {
            return null;
        }
        int width = bitmap.getWidth();
        int height = bitmap.getHeight();
        Tensor tensor = new Tensor(height, width, 3);
        int[] pixels = new int[width * height];
        bitmap.getPixels(pixels, 0, width, 0, 0, width, height);
        int pixelIndex = 0;
        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
                int color = pixels[pixelIndex++];
                int red = (color >> 16) & 0xff;
                int green = (color >> 8) & 0xff;
                int blue = color & 0xff;
                tensor.set(y, x, 0, red / 255.0);
                tensor.set(y, x, 1, green / 255.0);
                tensor.set(y, x, 2, blue / 255.0);
            }
        }
        return tensor;
    }
}