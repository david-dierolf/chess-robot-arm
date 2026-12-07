// ==========================================
// 1. HARDCODED ROBOT CALIBRATION CONSTANTS
// ==========================================
const ROBOT_CONFIG = {
    linkLength: 150,       // mm
    magnetExtension: 75,   // mm past wrist on bottom forearm
    s1: { x: -132.06, y: -16.08 },
    s1At90: 88.65,         // Bottom servo (right)
    s2At90: 50.95,         // Top servo (left)
    home: { left: 87, right: 93 },
    liftUp: 150,
    liftDown: 123,
    corners: {
        A1: { left: 52, right: 113 },
        A8: { left: 140, right: 128 },
        H1: { left: 41, right: 44 },
        H8: { left: 77, right: 42 }
    }
};

// ==========================================
// 2. 5-BAR INVERSE KINEMATICS SOLVER
// ==========================================
const LINK = ROBOT_CONFIG.linkLength;
const FOREARM_FULL = LINK + ROBOT_CONFIG.magnetExtension; // 225 mm
const S1 = ROBOT_CONFIG.s1;
const S2 = { x: S1.x, y: S1.y + LINK };

function circleIntersection(c1, r1, c2, r2, side) {
    const dx = c2.x - c1.x;
    const dy = c2.y - c1.y;
    const d = Math.hypot(dx, dy);
    if (d > r1 + r2 || d < Math.abs(r1 - r2) || d === 0) return null;

    const a = (r1 * r1 - r2 * r2 + d * d) / (2 * d);
    const h = Math.sqrt(Math.max(0, r1 * r1 - a * a));
    const x2 = c1.x + (a * dx) / d;
    const y2 = c1.y + (a * dy) / d;

    return {
        x: x2 + side * ((h * dy) / d),
        y: y2 - side * ((h * dx) / d)
    };
}

function normalizeDeg(deg) {
    return ((((deg + 180) % 360) + 360) % 360) - 180;
}

function forwardKinematics(leftDeg, rightDeg) {
    const rad = (deg) => (deg * Math.PI) / 180;
    const theta1 = rad(ROBOT_CONFIG.s1At90 + (rightDeg - 90));
    const theta2 = rad(ROBOT_CONFIG.s2At90 + (leftDeg - 90));

    const E1 = { x: S1.x + LINK * Math.cos(theta1), y: S1.y + LINK * Math.sin(theta1) };
    const E2 = { x: S2.x + LINK * Math.cos(theta2), y: S2.y + LINK * Math.sin(theta2) };

    const W = circleIntersection(E1, LINK, E2, LINK, 1);
    const ratio = FOREARM_FULL / LINK;
    return {
        x: E1.x + ratio * (W.x - E1.x),
        y: E1.y + ratio * (W.y - E1.y)
    };
}

// Precompute physical corner positions once from hardcoded calibration
const REAL_CORNERS = {
    A1: forwardKinematics(ROBOT_CONFIG.corners.A1.left, ROBOT_CONFIG.corners.A1.right),
    A8: forwardKinematics(ROBOT_CONFIG.corners.A8.left, ROBOT_CONFIG.corners.A8.right),
    H1: forwardKinematics(ROBOT_CONFIG.corners.H1.left, ROBOT_CONFIG.corners.H1.right),
    H8: forwardKinematics(ROBOT_CONFIG.corners.H8.left, ROBOT_CONFIG.corners.H8.right)
};

function squareToXY(square) {
    const col = square.toLowerCase().charCodeAt(0) - 97;
    const row = parseInt(square[1], 10) - 1;
    if (col < 0 || col > 7 || row < 0 || row > 7) {
        throw new Error(`Invalid square: ${square}`);
    }

    const u = col / 7;
    const v = row / 7;

    const bottomX = (1 - u) * REAL_CORNERS.A1.x + u * REAL_CORNERS.H1.x;
    const bottomY = (1 - u) * REAL_CORNERS.A1.y + u * REAL_CORNERS.H1.y;
    const topX = (1 - u) * REAL_CORNERS.A8.x + u * REAL_CORNERS.H8.x;
    const topY = (1 - u) * REAL_CORNERS.A8.y + u * REAL_CORNERS.H8.y;

    return {
        x: (1 - v) * bottomX + v * topX,
        y: (1 - v) * bottomY + v * topY
    };
}

function solveIK(targetX, targetY) {
    const M = { x: targetX, y: targetY };

    const E1 = circleIntersection(S1, LINK, M, FOREARM_FULL, -1);
    if (!E1) throw new Error(`Target (${targetX.toFixed(1)}, ${targetY.toFixed(1)}) out of reach for S1.`);

    const ratio = LINK / FOREARM_FULL;
    const W = {
        x: E1.x + ratio * (M.x - E1.x),
        y: E1.y + ratio * (M.y - E1.y)
    };

    const E2 = circleIntersection(S2, LINK, W, LINK, -1);
    if (!E2) throw new Error(`Target (${targetX.toFixed(1)}, ${targetY.toFixed(1)}) out of reach for S2.`);

    const deg = (rad) => (rad * 180) / Math.PI;
    const theta1 = deg(Math.atan2(E1.y - S1.y, E1.x - S1.x));
    const theta2 = deg(Math.atan2(E2.y - S2.y, E2.x - S2.x));

    const right = Math.round((90 + normalizeDeg(theta1 - ROBOT_CONFIG.s1At90)) * 10) / 10;
    const left = Math.round((90 + normalizeDeg(theta2 - ROBOT_CONFIG.s2At90)) * 10) / 10;

    return { left, right };
}

function solveSquare(square) {
    const { x, y } = squareToXY(square);
    return solveIK(x, y);
}

// ==========================================
// 3. WEBBLE UART & [Ready] HANDSHAKE
// ==========================================
const NUS_SERVICE_UUID = '6e400001-b5a3-f393-e0a9-e50e24dcca9e';
const MICROBIT_RX_WRITE_UUID = '6e400003-b5a3-f393-e0a9-e50e24dcca9e';
const MICROBIT_TX_NOTIFY_UUID = '6e400002-b5a3-f393-e0a9-e50e24dcca9e';

let writeCharacteristic = null;
let bleDevice = null;
let rxBuffer = "";
let readyResolver = null;
const textDecoder = new TextDecoder();

const connectBtn = document.getElementById('connectBtn');
const homeBtn = document.getElementById('homeBtn');
const resetBoardBtn = document.getElementById('resetBoardBtn');
const sendBtn = document.getElementById('sendBtn');
const dictateBtn = document.getElementById('dictateBtn');
const textInput = document.getElementById('textInput');
const statusDiv = document.getElementById('status');
const logDiv = document.getElementById('log');

function log(text) {
    logDiv.textContent += `\n${text}`;
    logDiv.scrollTop = logDiv.scrollHeight;
}

function updateStatus(text, color = '#222') {
    statusDiv.textContent = `Status: ${text}`;
    statusDiv.style.color = color;
}

function handleIncomingData(event) {
    const chunk = textDecoder.decode(event.target.value);
    logDiv.textContent += chunk;
    logDiv.scrollTop = logDiv.scrollHeight;

    rxBuffer += chunk;
    if (rxBuffer.includes("[Ready]")) {
        rxBuffer = "";
        if (readyResolver) {
            const resolve = readyResolver;
            readyResolver = null;
            resolve();
        }
    }
}

async function sendRaw(command) {
    if (!writeCharacteristic) return;
    const buffer = new TextEncoder().encode(command + "\n");
    if (writeCharacteristic.writeValueWithoutResponse) {
        await writeCharacteristic.writeValueWithoutResponse(buffer);
    } else {
        await writeCharacteristic.writeValue(buffer);
    }
    log(`[TX] ${command}`);
}

async function sendAndWait(command, timeoutMs = 10000) {
    if (!writeCharacteristic) {
        log(`[Offline Sim] ${command}`);
        return;
    }

    rxBuffer = "";
    const waitPromise = new Promise((resolve) => {
        readyResolver = resolve;
        setTimeout(() => {
            if (readyResolver === resolve) {
                readyResolver = null;
                log(`[Timeout on: ${command}]`);
                resolve();
            }
        }, timeoutMs);
    });

    await sendRaw(command);
    await waitPromise;
}

const PREFERRED_DEVICE_NAME = "BBC micro:bit [popug]";

async function connectToDevice(device) {
    bleDevice = device;
    updateStatus(`Connecting to ${bleDevice.name}...`, '#0056b3');

    const server = await bleDevice.gatt.connect();
    const service = await server.getPrimaryService(NUS_SERVICE_UUID);
    writeCharacteristic = await service.getCharacteristic(MICROBIT_RX_WRITE_UUID);

    const notifyChar = await service.getCharacteristic(MICROBIT_TX_NOTIFY_UUID);
    await notifyChar.startNotifications();
    notifyChar.addEventListener('characteristicvaluechanged', handleIncomingData);

    bleDevice.addEventListener('gattserverdisconnected', () => {
        updateStatus('Disconnected', '#dc3545');
        connectBtn.disabled = false;
        writeCharacteristic = null;
    });

    updateStatus(`Connected (${bleDevice.name})`, '#28a745');
    log(`[Connected] ${bleDevice.name}`);
    connectBtn.disabled = true;
}

async function connectMicrobit(allowPopup = true) {
    try {
        // 1. Check previously permitted devices for "BBC micro:bit [popug]"
        if (navigator.bluetooth && navigator.bluetooth.getDevices) {
            const knownDevices = await navigator.bluetooth.getDevices();
            const savedBot = knownDevices.find(d => d.name === PREFERRED_DEVICE_NAME);

            if (savedBot) {
                try {
                    await connectToDevice(savedBot);
                    return; // Connected silently!
                } catch (silentErr) {
                    log(`[Auto-connect skipped]: ${silentErr.message}`);
                }
            }
        }

        // 2. Fallback: Open browser picker popup (filtered to your micro:bit)
        if (!allowPopup) return;

        updateStatus('Scanning...', '#0056b3');
        const device = await navigator.bluetooth.requestDevice({
            filters: [{ name: PREFERRED_DEVICE_NAME }, { namePrefix: 'BBC m' }],
            optionalServices: [NUS_SERVICE_UUID]
        });

        await connectToDevice(device);
    } catch (err) {
        updateStatus(`Error: ${err.message}`, '#dc3545');
    }
}

// Button click tries silent reconnect first, then falls back to popup
connectBtn.addEventListener('click', () => connectMicrobit(true));

// Optional: Automatically try silent reconnect as soon as the page opens
window.addEventListener('load', () => connectMicrobit(false));


// ==========================================
// 4. BOARD STATE, VISUAL GRID & AUTO-CAPTURE
// ==========================================
const chessBoard = {
    pieces: new Map(), // Stores codes like "wP", "wN", "bQ", "bK"
    capturedWhiteCount: 0,
    capturedBlackCount: 0,

    reset() {
        this.pieces.clear();
        this.capturedWhiteCount = 0;
        this.capturedBlackCount = 0;

        const files = ["A", "B", "C", "D", "E", "F", "G", "H"];
        const backRank = ["R", "N", "B", "Q", "K", "B", "N", "R"];

        files.forEach((f, i) => {
            this.pieces.set(f + "1", "w" + backRank[i]);
            this.pieces.set(f + "2", "wP");
            this.pieces.set(f + "7", "bP");
            this.pieces.set(f + "8", "b" + backRank[i]);
        });

        this.render();
        log("[Board Reset]");
    },

    render() {
        const boardEl = document.getElementById('board');
        boardEl.innerHTML = "";
        const files = ["A", "B", "C", "D", "E", "F", "G", "H"];

        for (let row = 8; row >= 1; row--) {
            for (let col = 0; col < 8; col++) {
                const sq = files[col] + row;
                const code = this.pieces.get(sq); // e.g., "wK", "bP", or undefined

                const div = document.createElement('div');
                div.className = `sq ${(row + col) % 2 === 0 ? 'light' : 'dark'}`;

                let pieceHtml = "";
                if (code) {
                    const isWhite = code.startsWith("w");
                    const letter = code[1];
                    const bg = isWhite ? "#ffffff" : "#222222";
                    const fg = isWhite ? "#111111" : "#ffffff";
                    const border = isWhite ? "#222222" : "#ffffff";

                    pieceHtml = `<div class="piece" style="background:${bg}; color:${fg}; border:2px solid ${border}; display:flex; align-items:center; justify-content:center; font-weight:700; font-size:11px;">${letter}</div>`;
                }

                div.innerHTML = `<span class="label">${sq}</span>${pieceHtml}`;

                // Click cycles: Empty -> White Pawn (wP) -> Black Pawn (bP) -> Empty
                div.onclick = () => {
                    if (!code) this.pieces.set(sq, "wP");
                    else if (code.startsWith("w")) this.pieces.set(sq, "bP");
                    else this.pieces.delete(sq);
                    this.render();
                };

                boardEl.appendChild(div);
            }
        }
    },

    getGraveyardAngles(capturedColor = "black", index = 0) {
        if (typeof capturedColor === "number") {
            index = capturedColor;
            capturedColor = "black";
        }

        const step = Math.ceil((index % 5) / 2);
        const dir = (index % 2 === 1) ? 1 : -1;
        const lateralOffset = dir * step * 18;

        const isBlackPiece = (capturedColor === "black");
        const pLeft = isBlackPiece ? REAL_CORNERS.A1 : REAL_CORNERS.A8;
        const pRight = isBlackPiece ? REAL_CORNERS.H1 : REAL_CORNERS.H8;

        const edgeDx = pRight.x - pLeft.x;
        const edgeDy = pRight.y - pLeft.y;
        const edgeLen = Math.hypot(edgeDx, edgeDy);
        const ux = edgeDx / edgeLen;
        const uy = edgeDy / edgeLen;

        const outX = isBlackPiece ? uy : -uy;
        const outY = isBlackPiece ? -ux : ux;

        const midX = (pLeft.x + pRight.x) / 2;
        const midY = (pLeft.y + pRight.y) / 2;
        const borderDist = 36;

        const dropX = midX + ux * lateralOffset + outX * borderDist;
        const dropY = midY + uy * lateralOffset + outY * borderDist;

        log(`[Graveyard Target] (${dropX.toFixed(1)}, ${dropY.toFixed(1)})`);
        return solveIK(dropX, dropY);
    },

    async pickAndPlace(fromAngles, toAngles, dropHigh = false) {
        await sendAndWait("LIFTUP");
        await sendAndWait(`ARM ${fromAngles.left} ${fromAngles.right}`);
        await sendAndWait("LIFTDOWN");
        await sendAndWait("MAGON");
        await sendAndWait("LIFTUP");
        await sendAndWait(`ARM ${toAngles.left} ${toAngles.right}`);

        if (dropHigh) {
            await sendAndWait("MAGOFF");
        } else {
            await sendAndWait("LIFTDOWN");
            await sendAndWait("MAGOFF");
            await sendAndWait("LIFTUP");
        }
    },

    async executeMove(fromSq, toSq) {
        const from = fromSq.toUpperCase();
        const to = toSq.toUpperCase();

        const movingCode = this.pieces.get(from);
        const victimCode = this.pieces.get(to);

        if (victimCode) {
            const victimColor = victimCode.startsWith("b") ? "black" : "white";
            const slotIndex = (victimColor === "black")
                ? this.capturedBlackCount++
                : this.capturedWhiteCount++;

            const sideLabel = (victimColor === "black") ? "White's side" : "Black's side";
            log(`[Capture] ${victimCode} on ${to} -> ${sideLabel} #${slotIndex + 1} (Air Drop!)`);

            const graveyardAngles = this.getGraveyardAngles(victimColor, slotIndex);
            await this.pickAndPlace(solveSquare(to), graveyardAngles, true);
        }

        log(`[Move] ${from} -> ${to}`);
        await this.pickAndPlace(solveSquare(from), solveSquare(to), false);
        await sendAndWait("HOME");

        this.pieces.delete(from);
        this.pieces.set(to, movingCode || "wP");
        this.render();
    }
};

chessBoard.reset();
// ==========================================
// 5. VOICE & TEXT COMMAND ROUTING (NATO + CONTINUOUS)
// ==========================================

/**
 * Normalizes spoken chess commands:
 * - Maps NATO phonetic alphabet (Alpha..Hotel -> A..H)
 * - Fixes spoken numbers & common homophones ("before" -> "B4", "echo two" -> "E2")
 */
function sanitizeSpeechText(raw) {
    let text = raw.trim().toUpperCase();

    // 1. Convert NATO phonetic words (A-H) into single file letters
    const natoMap = [
        [/\b(ALPHA|ALFA)\b/g, "A"],
        [/\bBRAVO\b/g, "B"],
        [/\bCHARLIE\b/g, "C"],
        [/\bDELTA\b/g, "D"],
        [/\bECHO\b/g, "E"],
        [/\bFOXTROT\b/g, "F"],
        [/\bGOLF\b/g, "G"],
        [/\bHOTEL\b/g, "H"]
    ];

    for (const [pattern, letter] of natoMap) {
        text = text.replace(pattern, letter);
    }

    // 2. Fix common homophones and spoken rank numbers
    const phoneticFixes = [
        [/\bBEFORE\b/g, "B4"],
        [/\bBE\s*([1-8])\b/g, "B$1"],
        [/\bBEE\s*([1-8])\b/g, "B$1"],
        [/\bSEE\s*([1-8])\b/g, "C$1"],
        [/\bSEA\s*([1-8])\b/g, "C$1"],
        [/\bDEE\s*([1-8])\b/g, "D$1"],
        [/\bGEE\s*([1-8])\b/g, "G$1"],
        [/\b([A-H])\s+ONE\b/g, "$11"],
        [/\b([A-H])\s+TO\b/g, "$12"],
        [/\b([A-H])\s+TWO\b/g, "$12"],
        [/\b([A-H])\s+THREE\b/g, "$13"],
        [/\b([A-H])\s+FOR\b/g, "$14"],
        [/\b([A-H])\s+FOUR\b/g, "$14"],
        [/\b([A-H])\s+FIVE\b/g, "$15"],
        [/\b([A-H])\s+SIX\b/g, "$16"],
        [/\b([A-H])\s+SEVEN\b/g, "$17"],
        [/\b([A-H])\s+EIGHT\b/g, "$18"],
        // Join separated letter + digit (e.g., "E 4" -> "E4" after NATO replacement)
        [/\b([A-H])\s+([1-8])\b/g, "$1$2"]
    ];

    for (const [pattern, replacement] of phoneticFixes) {
        text = text.replace(pattern, replacement);
    }

    return text;
}

let isRobotBusy = false;

async function processInput(raw) {
    const clean = sanitizeSpeechText(raw);
    if (!clean) return;

    if (isRobotBusy) {
        log(`[Ignored while moving]: "${clean}"`);
        return;
    }

    isRobotBusy = true;
    try {
        // 1. Direct hardware voice phrases
        if (clean === "LIFT UP" || clean === "LIFTUP") {
            await sendAndWait("LIFTUP");
            return;
        }
        if (clean === "LIFT DOWN" || clean === "LIFTDOWN") {
            await sendAndWait("LIFTDOWN");
            return;
        }
        if (clean === "MAGNET ON" || clean === "MAG ON" || clean === "MAGON") {
            await sendAndWait("MAGON");
            return;
        }
        if (clean === "MAGNET OFF" || clean === "MAG OFF" || clean === "MAGOFF") {
            await sendAndWait("MAGOFF");
            return;
        }
        if (clean === "HOME" || clean === "GO HOME") {
            await sendAndWait("HOME");
            return;
        }

        // 2. "GO TO E5" / "GOTO E5" / "GOT E5" -> safely hover over square E5
        const gotoMatch = clean.match(/^(?:GO\s*TO|GOTO|GOT)\s+([A-H][1-8])$/);
        if (gotoMatch) {
            const sq = gotoMatch[1];
            const pos = solveSquare(sq);
            log(`[Goto] Hovering over ${sq} -> ARM ${pos.left} ${pos.right}`);
            await sendAndWait("LIFTUP");
            await sendAndWait(`ARM ${pos.left} ${pos.right}`);
            return;
        }

        // 3. "MOVE E2 E4" or "MOVE ECHO 2 TO ECHO 4"
        const moveMatch = clean.match(/^MOVE\s+([A-H][1-8])\s+(?:TO\s+)?([A-H][1-8])$/);
        if (moveMatch) {
            await chessBoard.executeMove(moveMatch[1], moveMatch[2]);
            return;
        }

        // 4. "RESET" or "RESET BOARD"
        if (/^RESET(\s*BOARD)?$/.test(clean)) {
            chessBoard.reset();
            return;
        }

        // 5. Fallback: pass raw uppercase command directly to micro:bit
        await sendAndWait(clean);
    } finally {
        isRobotBusy = false;
    }
}

sendBtn.onclick = () => processInput(textInput.value);
textInput.addEventListener('keydown', (e) => {
    if (e.key === 'Enter' && !sendBtn.disabled) processInput(textInput.value);
});
homeBtn.onclick = () => sendAndWait("HOME");
resetBoardBtn.onclick = () => chessBoard.reset();

// ==========================================
// 6. CONTINUOUS VOICE RECOGNITION TOGGLE
// ==========================================
const SpeechRecognition = window.SpeechRecognition || window.webkitSpeechRecognition;
if (SpeechRecognition) {
    const recognition = new SpeechRecognition();
    recognition.continuous = true;     // Stays active across multiple moves
    recognition.interimResults = true; // Shows live words in text box as you speak
    recognition.lang = 'en-US';

    let continuousMode = false;
    let isRecognizing = false;

    recognition.onstart = () => {
        isRecognizing = true;
        dictateBtn.textContent = '🛑 Voice ON (Click to Stop)';
        dictateBtn.classList.add('listening');
    };

    recognition.onend = () => {
        isRecognizing = false;
        // Chrome automatically stops continuous recognition after ~60s of silence;
        // restart automatically if the user hasn't toggled Voice OFF
        if (continuousMode) {
            try {
                recognition.start();
            } catch (e) { /* ignore rapid restart error */ }
        } else {
            dictateBtn.textContent = '🎙️ Start Voice';
            dictateBtn.classList.remove('listening');
        }
    };

    recognition.onresult = (event) => {
        const lastIdx = event.results.length - 1;
        const result = event.results[lastIdx];
        const transcript = result[0].transcript;

        // Show live preview in the text box while speaking
        textInput.value = transcript;

        // Only execute once the speaker pauses and Chrome finalizes the phrase
        if (result.isFinal) {
            log(`[Voice] "${transcript.trim()}"`);
            processInput(transcript);
        }
    };

    recognition.onerror = (e) => {
        if (e.error !== 'no-speech') {
            log(`[Voice Error] ${e.error}`);
        }
    };

    dictateBtn.textContent = '🎙️ Start Voice';
    dictateBtn.onclick = () => {
        continuousMode = !continuousMode;
        if (continuousMode && !isRecognizing) {
            recognition.start();
        } else if (!continuousMode && isRecognizing) {
            recognition.stop();
        }
    };
} else {
    dictateBtn.disabled = true;
    dictateBtn.textContent = 'Voice Unsupported';
}
