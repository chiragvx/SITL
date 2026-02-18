import { WebSocketServer } from 'ws';
import dgram from 'dgram';

const MAVLINK_PORT = 14550;
const WS_PORT = 8080;

// UDP Socket for MAVLink
const udp = dgram.createSocket('udp4');

// WebSocket Server for Browser GCS
const wss = new WebSocketServer({ port: WS_PORT });

let browserClient = null;

wss.on('connection', (ws) => {
    console.log('Browser GCS connected');
    browserClient = ws;

    ws.on('message', (message) => {
        // From Browser -> MAVLink SITL
        // We expect binary MAVLink packets
        udp.send(Buffer.from(message), MAVLINK_PORT, '127.0.0.1');
    });

    ws.on('close', () => {
        console.log('Browser GCS disconnected');
        browserClient = null;
    });
});

udp.on('message', (msg, rinfo) => {
    // From MAVLink SITL -> Browser GCS
    if (browserClient && browserClient.readyState === 1) {
        browserClient.send(msg);
    }
});

udp.on('error', (err) => {
    console.error(`UDP Error: ${err.stack}`);
});

udp.bind(MAVLINK_PORT, () => {
    console.log(`MAVLink Bridge listening on UDP ${MAVLINK_PORT}`);
    console.log(`WebSocket Server running on ws://localhost:${WS_PORT}`);
});
