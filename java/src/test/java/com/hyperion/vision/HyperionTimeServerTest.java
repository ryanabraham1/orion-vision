package com.hyperion.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.SocketTimeoutException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.jupiter.api.Test;

class HyperionTimeServerTest {
  @Test
  void answersPingsAndIgnoresGarbage() throws Exception {
    HyperionTimeServer server = new HyperionTimeServer(0, () -> 987_654_321L);
    try (DatagramSocket client = new DatagramSocket()) {
      client.setSoTimeout(500);
      InetAddress lo = InetAddress.getLoopbackAddress();

      byte[] ping = new byte[16];
      ByteBuffer.wrap(ping).order(ByteOrder.LITTLE_ENDIAN)
          .put(HyperionTimeServer.MAGIC).put((byte) 1).put((byte) 1).putShort((short) 0)
          .putLong(42_000_000_123L);
      client.send(new DatagramPacket(ping, ping.length, lo, server.port()));

      byte[] buf = new byte[64];
      DatagramPacket resp = new DatagramPacket(buf, buf.length);
      client.receive(resp);
      assertEquals(32, resp.getLength());
      ByteBuffer b = ByteBuffer.wrap(buf).order(ByteOrder.LITTLE_ENDIAN);
      byte[] magic = new byte[4];
      b.get(magic);
      assertArrayEquals(HyperionTimeServer.MAGIC, magic);
      assertEquals(1, b.get());
      assertEquals(2, b.get());
      b.getShort();
      assertEquals(42_000_000_123L, b.getLong());
      assertEquals(987_654_321L, b.getLong());
      assertEquals(server.epoch(), b.getInt());
      assertEquals(1, server.getPingCount());

      // Wrong size, wrong magic and wrong type are dropped silently.
      client.send(new DatagramPacket(new byte[5], 5, lo, server.port()));
      byte[] bad = ping.clone();
      bad[0] = 'X';
      client.send(new DatagramPacket(bad, bad.length, lo, server.port()));
      byte[] pongType = ping.clone();
      pongType[5] = 2;
      client.send(new DatagramPacket(pongType, pongType.length, lo, server.port()));
      client.setSoTimeout(150);
      assertThrows(SocketTimeoutException.class, () -> client.receive(resp));
      assertEquals(1, server.getPingCount());
    } finally {
      server.close();
    }
  }
}
