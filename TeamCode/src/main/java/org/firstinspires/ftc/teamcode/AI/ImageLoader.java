package org.firstinspires.ftc.teamcode.AI;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Color;
import java.io.File;
import java.io.IOException;

public class ImageLoader {
    public static Tensor loadImage(String filePath) throws IOException {
        File file = new File(filePath);
        if (!file.exists()) {
            throw new IOException("File does not exists: " + filePath);
        }
        Bitmap img = BitmapFactory.decodeFile(filePath);
        if (img == null) {
            throw new IOException("Could not read image. Ensure the file path is correct and it is a valid format (jpg, png).");
        }
        int height = img.getHeight();
        int width = img.getWidth();
        Tensor imageTensor = new Tensor(height, width, 3);
        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
                int pixel = img.getPixel(x, y);
                imageTensor.set(y, x, 0, Color.red(pixel) / 255.0);
                imageTensor.set(y, x, 1, Color.green(pixel) / 255.0);
                imageTensor.set(y, x, 2, Color.blue(pixel) / 255.0);
            }
        }
        img.recycle();
        return imageTensor;
    }
    public static Tensor bitmapToTensor(Bitmap bitmap) {
        if (bitmap == null) {
            return null;
        }
        int height = bitmap.getHeight();
        int width = bitmap.getWidth();
        Tensor imageTensor = new Tensor(height, width, 3);
        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
                int pixel = bitmap.getPixel(x,y);
                imageTensor.set(y, x, 0, Color.red(pixel) / 255.0);
                imageTensor.set(y, x, 1, Color.green(pixel) / 255.0);
                imageTensor.set(y, x, 2, Color.blue(pixel) / 255.0);
            }
        }
        return imageTensor;
    }
}