package frc.robot;

import org.wpilib.util.struct.Struct;
import org.wpilib.util.struct.StructSerializable;
import java.nio.ByteBuffer;

/** One AprilTag's four corner pixels. Matches the node's TagDetectionStruct.h schema. */
public record TagDetection(int id, double[] corners) implements StructSerializable {
    public static final Struct<TagDetection> struct =
            new Struct<>() {
                @Override
                public Class<TagDetection> getTypeClass() {
                    return TagDetection.class;
                }

                @Override
                public String getTypeName() {
                    return "TagDetection";
                }

                @Override
                public int getSize() {
                    return INT32_SIZE + 8 * DOUBLE_SIZE;
                }

                @Override
                public String getSchema() {
                    return "uint32 id;double cx1;double cy1;double cx2;double cy2;"
                            + "double cx3;double cy3;double cx4;double cy4";
                }

                @Override
                public TagDetection unpack(ByteBuffer bb) {
                    int id = bb.getInt();
                    double[] c = new double[8];
                    for (int i = 0; i < 8; i++) c[i] = bb.getDouble();
                    return new TagDetection(id, c);
                }

                @Override
                public void pack(ByteBuffer bb, TagDetection value) {
                    bb.putInt(value.id);
                    for (double c : value.corners) bb.putDouble(c);
                }
            };
}
