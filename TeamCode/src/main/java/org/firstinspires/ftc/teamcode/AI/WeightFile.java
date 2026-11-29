package org.firstinspires.ftc.teamcode.AI;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.zip.CRC32;

/**
 * The ".cvw" weight file: named float32 tensors plus string metadata, little-endian, with a CRC32
 * so a truncated or corrupted copy is rejected instead of loaded. Written by tools/weights_io.py
 * on the laptop (or by this class), read on the Control Hub.
 *
 *   "CVW1"  u32 version(=1)
 *   u32 metaCount     { u32 keyLen, key(UTF-8), u32 valueLen, value(UTF-8) } ...
 *   u32 tensorCount   { u32 nameLen, name(UTF-8), u32 ndim, u32 dim[ndim], float32 data[prod(dim)] } ...
 *   u32 crc32 of every byte before this field
 *
 * Tensor data is row-major (C order), the same as NumPy's default.
 */
public final class WeightFile {
    public static final String MAGIC = "CVW1";
    public static final int VERSION = 1;
    private static final int MAX_NAME_BYTES = 1024;
    private static final int MAX_DIMS = 8;

    /** Thrown for any problem with a weight file's contents or compatibility. */
    public static final class FormatException extends IOException {
        public FormatException(String message) {
            super(message);
        }
    }

    public static final class Entry {
        public final int[] shape;
        public final float[] data;

        Entry(int[] shape, float[] data) {
            this.shape = shape;
            this.data = data;
        }
    }

    private final Map<String, String> meta = new LinkedHashMap<>();
    private final Map<String, Entry> tensors = new LinkedHashMap<>();

    public void putMeta(String key, String value) {
        meta.put(key, value);
    }

    public String getMeta(String key) {
        return meta.get(key);
    }

    public Map<String, String> getAllMeta() {
        return meta;
    }

    public Map<String, Entry> getAllTensors() {
        return tensors;
    }

    public boolean hasTensor(String name) {
        return tensors.containsKey(name);
    }

    public void putTensor(String name, int[] shape, double[] values) {
        if (values.length != elementCount(shape)) {
            throw new IllegalArgumentException(name + ": " + values.length + " values do not fit shape " + shapeToString(shape));
        }
        float[] data = new float[values.length];
        for (int i = 0; i < data.length; i++) {
            data[i] = (float) values[i];
        }
        tensors.put(name, new Entry(shape.clone(), data));
    }

    /** The tensor with exactly this shape, or a FormatException saying what was found instead. */
    public Entry requireTensor(String name, int... expectedShape) throws FormatException {
        Entry entry = tensors.get(name);
        if (entry == null) {
            throw new FormatException("file has no tensor '" + name + "'");
        }
        if (!java.util.Arrays.equals(entry.shape, expectedShape)) {
            throw new FormatException("'" + name + "' has shape " + shapeToString(entry.shape)
                    + " but this build needs " + shapeToString(expectedShape));
        }
        return entry;
    }

    public static int elementCount(int[] shape) {
        long n = 1;
        for (int d : shape) {
            n *= d;
            if (d < 0 || n > Integer.MAX_VALUE) {
                throw new IllegalArgumentException("bad shape " + shapeToString(shape));
            }
        }
        return (int) n;
    }

    public static String shapeToString(int[] shape) {
        StringBuilder s = new StringBuilder("[");
        for (int i = 0; i < shape.length; i++) {
            s.append(i == 0 ? "" : ", ").append(shape[i]);
        }
        return s.append("]").toString();
    }

    // ---- writing ----------------------------------------------------------------------------

    public byte[] toBytes() {
        int size = 4 + 4 + 4 + 4 + 4;
        for (Map.Entry<String, String> m : meta.entrySet()) {
            size += 8 + utf8(m.getKey()).length + utf8(m.getValue()).length;
        }
        for (Map.Entry<String, Entry> t : tensors.entrySet()) {
            size += 4 + utf8(t.getKey()).length + 4 + 4 * t.getValue().shape.length + 4 * t.getValue().data.length;
        }
        ByteBuffer buf = ByteBuffer.allocate(size).order(ByteOrder.LITTLE_ENDIAN);
        buf.put(MAGIC.getBytes(StandardCharsets.US_ASCII));
        buf.putInt(VERSION);
        buf.putInt(meta.size());
        for (Map.Entry<String, String> m : meta.entrySet()) {
            putString(buf, m.getKey());
            putString(buf, m.getValue());
        }
        buf.putInt(tensors.size());
        for (Map.Entry<String, Entry> t : tensors.entrySet()) {
            putString(buf, t.getKey());
            buf.putInt(t.getValue().shape.length);
            for (int d : t.getValue().shape) {
                buf.putInt(d);
            }
            buf.asFloatBuffer().put(t.getValue().data);
            buf.position(buf.position() + 4 * t.getValue().data.length);
        }
        CRC32 crc = new CRC32();
        crc.update(buf.array(), 0, buf.position());
        buf.putInt((int) crc.getValue());
        return buf.array();
    }

    /** Writes via a temp file and rename, so an interrupted write never leaves a half file under the real name. */
    public void write(File file) throws IOException {
        File dir = file.getAbsoluteFile().getParentFile();
        if (dir != null) {
            dir.mkdirs();
        }
        File temp = new File(file.getPath() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(temp)) {
            out.write(toBytes());
            out.getFD().sync();
        }
        if (file.exists() && !file.delete()) {
            throw new IOException("could not replace " + file);
        }
        if (!temp.renameTo(file)) {
            throw new IOException("could not rename " + temp + " to " + file);
        }
    }

    private static byte[] utf8(String s) {
        return s.getBytes(StandardCharsets.UTF_8);
    }

    private static void putString(ByteBuffer buf, String s) {
        byte[] bytes = utf8(s);
        buf.putInt(bytes.length);
        buf.put(bytes);
    }

    // ---- reading ----------------------------------------------------------------------------

    public static WeightFile read(File file) throws IOException {
        if (!file.isFile()) {
            throw new FormatException("file not found: " + file.getPath());
        }
        return fromBytes(Files.readAllBytes(file.toPath()));
    }

    public static WeightFile read(InputStream in) throws IOException {
        java.io.ByteArrayOutputStream all = new java.io.ByteArrayOutputStream();
        byte[] chunk = new byte[65536];
        int n;
        while ((n = in.read(chunk)) > 0) {
            all.write(chunk, 0, n);
        }
        return fromBytes(all.toByteArray());
    }

    public static WeightFile fromBytes(byte[] bytes) throws FormatException {
        if (bytes.length < 20) {
            throw new FormatException("file is too small to be a weight file (" + bytes.length + " bytes)");
        }
        ByteBuffer buf = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
        byte[] magic = new byte[4];
        buf.get(magic);
        if (!MAGIC.equals(new String(magic, StandardCharsets.US_ASCII))) {
            throw new FormatException("not a CONVERGENCE weight file (bad magic bytes)");
        }
        int bodyEnd = bytes.length - 4;
        CRC32 crc = new CRC32();
        crc.update(bytes, 0, bodyEnd);
        int storedCrc = ByteBuffer.wrap(bytes, bodyEnd, 4).order(ByteOrder.LITTLE_ENDIAN).getInt();
        if ((int) crc.getValue() != storedCrc) {
            throw new FormatException("checksum mismatch: the file is corrupted or incomplete (re-copy it)");
        }
        int version = buf.getInt();
        if (version != VERSION) {
            throw new FormatException("unsupported weight file version " + version + " (this build reads " + VERSION + ")");
        }
        WeightFile result = new WeightFile();
        int metaCount = checkedCount(buf, bodyEnd, 8, "metadata");
        for (int i = 0; i < metaCount; i++) {
            String key = getString(buf, bodyEnd);
            String value = getString(buf, bodyEnd);
            result.meta.put(key, value);
        }
        int tensorCount = checkedCount(buf, bodyEnd, 8, "tensor");
        for (int i = 0; i < tensorCount; i++) {
            String name = getString(buf, bodyEnd);
            int ndim = need(buf, bodyEnd, 4) ? buf.getInt() : 0;
            if (ndim < 0 || ndim > MAX_DIMS) {
                throw new FormatException("tensor '" + name + "' has an invalid number of dimensions (" + ndim + ")");
            }
            int[] shape = new int[ndim];
            long count = 1;
            for (int d = 0; d < ndim; d++) {
                if (!need(buf, bodyEnd, 4)) {
                    throw new FormatException("file ends inside the shape of '" + name + "'");
                }
                shape[d] = buf.getInt();
                if (shape[d] < 0) {
                    throw new FormatException("tensor '" + name + "' has a negative dimension");
                }
                count *= shape[d];
            }
            if (count * 4 > bodyEnd - buf.position()) {
                throw new FormatException("file ends inside the data of '" + name + "'");
            }
            float[] data = new float[(int) count];
            buf.asFloatBuffer().get(data);
            buf.position(buf.position() + 4 * data.length);
            result.tensors.put(name, new Entry(shape, data));
        }
        if (buf.position() != bodyEnd) {
            throw new FormatException("unexpected extra data after the last tensor");
        }
        return result;
    }

    private static boolean need(ByteBuffer buf, int limit, int bytes) {
        return buf.position() + bytes <= limit;
    }

    private static int checkedCount(ByteBuffer buf, int limit, int minBytesEach, String what) throws FormatException {
        if (!need(buf, limit, 4)) {
            throw new FormatException("file ends before the " + what + " count");
        }
        int count = buf.getInt();
        if (count < 0 || (long) count * minBytesEach > limit - buf.position()) {
            throw new FormatException("invalid " + what + " count (" + count + ")");
        }
        return count;
    }

    private static String getString(ByteBuffer buf, int limit) throws FormatException {
        if (!need(buf, limit, 4)) {
            throw new FormatException("file ends inside a name");
        }
        int len = buf.getInt();
        if (len < 0 || len > MAX_NAME_BYTES * 64 || !need(buf, limit, len)) {
            throw new FormatException("invalid string length (" + len + ")");
        }
        byte[] bytes = new byte[len];
        buf.get(bytes);
        return new String(bytes, StandardCharsets.UTF_8);
    }
}
