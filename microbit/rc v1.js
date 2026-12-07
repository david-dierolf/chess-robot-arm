/**
 * Quintic S-curve ease-in-out: zero velocity AND zero acceleration at start/end
 */
function easeInOut(t: number): number {
    return t * t * t * (t * (t * 6 - 15) + 10)
}

/**
 * Smoothly moves the Z-lift servo (S4) with micro-stepped quintic S-curve
 */
function smoothLift(targetLift: number) {
    let delta = targetLift - currentLift
    let steps = Math.round(Math.abs(delta) * 3)
    if (steps < 1) {
        steps = 1
    }

    for (let i = 1; i <= steps; i++) {
        let t = i / steps
        let eased = easeInOut(t)
        let pos = Math.round(currentLift + delta * eased)
        motor.servo(motor.Servos.S4, pos)
        basic.pause(15)
    }

    motor.servo(motor.Servos.S4, Math.round(targetLift))
    currentLift = targetLift
}

function smoothArm(targetLeft: number, targetRight: number) {
    let leftDelta = targetLeft - currentLeft
    let rightDelta = targetRight - currentRight

    // Adjust multiplier (1.5 = fast, 2 = medium-fast, 3 = ultra-smooth)
    let steps = Math.round(Math.max(Math.abs(leftDelta), Math.abs(rightDelta)) * 2)
    if (steps < 1) {
        steps = 1
    }

    for (let i = 1; i <= steps; i++) {
        let t = i / steps
        let eased = easeInOut(t)
        let leftPos = Math.round(currentLeft + leftDelta * eased)
        let rightPos = Math.round(currentRight + rightDelta * eased)

        motor.servo(motor.Servos.S2, leftPos)
        motor.servo(motor.Servos.S1, rightPos)
        basic.pause(15)
    }

    motor.servo(motor.Servos.S2, Math.round(targetLeft))
    motor.servo(motor.Servos.S1, Math.round(targetRight))
    currentLeft = targetLeft
    currentRight = targetRight
}


function home() {
    smoothLift(liftUp)
    smoothArm(homeLeft, homeRight)
}

bluetooth.onBluetoothConnected(function () {
    basic.showIcon(IconNames.Yes)
})

bluetooth.onBluetoothDisconnected(function () {
    basic.showIcon(IconNames.No)
})

bluetooth.onUartDataReceived(serial.delimiters(Delimiters.NewLine), function () {
    msg = bluetooth.uartReadUntil(serial.delimiters(Delimiters.NewLine)).trim()
    if (msg.length > 0) {
        bluetooth.uartWriteString("[RX] " + msg + "\r\n")
        processCommand(msg)
    }
})

function processCommand(cmd: string) {
    if (cmd == "MAGON") {
        motor.MotorRun(motor.Motors.M4, motor.Dir.CCW, 255)
        basic.pause(150)
        bluetooth.uartWriteString("[Ready]\r\n")
        return
    }
    if (cmd == "MAGOFF") {
        motor.motorStop(motor.Motors.M4)
        basic.pause(150)
        bluetooth.uartWriteString("[Ready]\r\n")
        return
    }
    if (cmd.substr(0, 5) == "LIFT ") {
        angle = parseInt(cmd.substr(5))
        smoothLift(angle)
        bluetooth.uartWriteString("[Ready]\r\n")
        return
    }
    if (cmd == "LIFTUP") {
        smoothLift(liftUp)
        bluetooth.uartWriteString("[Ready]\r\n")
        return
    }
    if (cmd == "LIFTDOWN") {
        smoothLift(liftDown)
        bluetooth.uartWriteString("[Ready]\r\n")
        return
    }
    if (cmd == "HOME") {
        home()
        bluetooth.uartWriteString("[Ready]\r\n")
        return
    }
    if (cmd.substr(0, 5) == "SYNC ") {
        rest = cmd.substr(5)
        parts = rest.split(" ")
        if (parts.length == 2) {
            currentLeft = parseFloat(parts[0])
            currentRight = parseFloat(parts[1])
            bluetooth.uartWriteString("[SYNCED]\r\n")
        } else {
            bluetooth.uartWriteString("[ERROR]\r\n")
        }
        return
    }
    if (cmd.substr(0, 4) == "ARM ") {
        rest = cmd.substr(4)
        parts = rest.split(" ")
        if (parts.length == 2) {
            let targetLeft = parseFloat(parts[0])
            let targetRight = parseFloat(parts[1])
            smoothArm(targetLeft, targetRight)
            bluetooth.uartWriteString("[Ready]\r\n")
        } else {
            bluetooth.uartWriteString("[ERROR]\r\n")
        }
        return
    }
}

let parts: string[] = []
let rest = ""
let angle = 0
let msg = ""

let homeLeft = 87
let homeRight = 93
let liftUp = 120
let liftDown = 50

let currentLeft = homeLeft
let currentRight = homeRight
let currentLift = liftUp

// Set initial startup position directly before enabling smooth tracking
motor.servo(motor.Servos.S4, liftUp)
basic.pause(150)
motor.servo(motor.Servos.S2, homeLeft)
motor.servo(motor.Servos.S1, homeRight)

bluetooth.startUartService()
basic.showIcon(IconNames.Heart)
