package com.hyperion.vision;

import edu.wpi.first.networktables.NetworkTablesJNI;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.SocketException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.function.LongSupplier;

/**
 * UDP time responder the Hyperion coprocessor synchronises its clock against (see
 * docs/NT_SCHEMA.md). It answers each ping with the robot time at the moment the ping arrived.
 * Started automatically by {@link HyperionRobotState}; it is safe to call {@link #start()} more
 * than once.
 */
public final class HyperionTimeServer {
  public static final int PORT = 5809;
  static final int PING_BYTES = 16;
  static final int PONG_BYTES = 32;
  static final byte[] MAGIC = {'H', 'Y', 'T', 'S'};

  private static HyperionTimeServer instance;

  private final LongSupplier clockMicros;
  private final int epoch;
  private final DatagramSocket socket;
  private final Thread thread;
  private volatile long pings;

  /** Starts the shared responder on the default port using the robot (FPGA / NT) clock. */
  public static synchronized HyperionTimeServer start() {
    if (instance == null) {
      try {
        instance = new HyperionTimeServer(PORT, NetworkTablesJNI::now);
      } catch (SocketException e) {
        System.err.println("[hyperion] could not start time server on UDP " + PORT + ": " + e);
        return null;
      }
    }
    return instance;
  }

  HyperionTimeServer(int port, LongSupplier clockMicros) throws SocketException {
    this.clockMicros = clockMicros;
    this.epoch = (int) (System.nanoTime() ^ (System.currentTimeMillis() * 0x9E3779B97F4A7C15L));
    this.socket = new DatagramSocket(port);
    this.thread = new Thread(this::run, "HyperionTimeServer");
    thread.setDaemon(true);
    thread.setPriority(Thread.MAX_PRIORITY);
    thread.start();
  }

  int port() {
    return socket.getLocalPort();
  }

  int epoch() {
    return epoch;
  }

  /** Number of pings answered; useful to confirm the coprocessor is reaching the robot. */
  public long getPingCount() {
    return pings;
  }

  /** Stops the responder (tests only; robot code never needs this). */
  public void close() {
    socket.close();
  }

  private void run() {
    byte[] in = new byte[64];
    byte[] out = new byte[PONG_BYTES];
    DatagramPacket packet = new DatagramPacket(in, in.length);
    ByteBuffer reply = ByteBuffer.wrap(out).order(ByteOrder.LITTLE_ENDIAN);
    while (!socket.isClosed()) {
      try {
        packet.setLength(in.length);
        socket.receive(packet);
        long now = clockMicros.getAsLong();
        if (packet.getLength() != PING_BYTES
            || in[0] != MAGIC[0] || in[1] != MAGIC[1] || in[2] != MAGIC[2] || in[3] != MAGIC[3]
            || in[4] != 1 || in[5] != 1) {
          continue;
        }
        reply.clear();
        reply.put(MAGIC).put((byte) 1).put((byte) 2).putShort((short) 0);
        reply.put(in, 8, 8);
        reply.putLong(now).putInt(epoch).putInt(0);
        socket.send(new DatagramPacket(out, PONG_BYTES, packet.getSocketAddress()));
        pings++;
      } catch (Exception e) {
        if (socket.isClosed()) {
          return;
        }
      }
    }
  }
}
