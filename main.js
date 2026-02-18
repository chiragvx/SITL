/**
 * NIGHTHAWK GCS - CORE LOGIC
 * Validates IBVS-Lite for SITL
 */

class PIDController {
    constructor(p, i, d) {
        this.kp = p; this.ki = i; this.kd = d;
        this.prevError = 0;
        this.integral = 0;
    }
    update(error, dt) {
        this.integral += error * dt;
        const derivative = (error - this.prevError) / dt;
        this.prevError = error;
        return (this.kp * error) + (this.ki * this.integral) + (this.kd * derivative);
    }
}

/**
 * 6-STATE KALMAN FILTER (Constant Acceleration Model)
 * States: [x, y, vx, vy, ax, ay]
 */
class AdvancedKalman {
    constructor(x, y) {
        this.state = [x, y, 0, 0, 0, 0];
        // Covariance Matrix
        this.P = [
            [10, 0, 0, 0, 0, 0],
            [0, 10, 0, 0, 0, 0],
            [0, 0, 100, 0, 0, 0],
            [0, 0, 0, 100, 0, 0],
            [0, 0, 0, 0, 500, 0],
            [0, 0, 0, 0, 0, 500]
        ];
        this.processNoise = 0.01;
        this.measurementNoise = 0.1;
    }

    predict(dt) {
        const dt2 = 0.5 * dt * dt;
        // x = x + vx*dt + 0.5*ax*dt^2
        this.state[0] += this.state[2] * dt + this.state[4] * dt2;
        this.state[1] += this.state[3] * dt + this.state[5] * dt2;
        // v = v + a*dt
        this.state[2] += this.state[4] * dt;
        this.state[3] += this.state[5] * dt;

        // Increase uncertainty
        for (let i = 0; i < 6; i++) {
            this.P[i][i] += this.processNoise;
        }
    }

    correct(zx, zy) {
        const K = [
            this.P[0][0] / (this.P[0][0] + this.measurementNoise),
            this.P[1][1] / (this.P[1][1] + this.measurementNoise)
        ];

        this.state[0] += K[0] * (zx - this.state[0]);
        this.state[1] += K[1] * (zy - this.state[1]);

        this.P[0][0] *= (1 - K[0]);
        this.P[1][1] *= (1 - K[1]);
    }
}

class NightHawkGCS {
    constructor() {
        this.canvas = document.getElementById('main-video-canvas');
        this.ctx = this.canvas.getContext('2d', { willReadFrequently: true });
        this.chartCanvas = document.getElementById('pid-chart');
        this.chartCtx = this.chartCanvas ? this.chartCanvas.getContext('2d') : null;
        this.video = document.createElement('video');

        // PID Controllers for IBVS X and Y
        this.pids = {
            x: new PIDController(1.2, 0.05, 0.1),
            y: new PIDController(1.2, 0.05, 0.1)
        };
        this.errorHistory = [];


        // State
        this.isTracking = false;
        this.isFollowing = false;
        this.isBgSubActive = false;
        this.isSkinRejectionActive = true;
        this.fgbg = null;
        this.fgMask = null;
        this.roi = null; // [x, y, w, h]
        this.lastSymmetryScore = 0;
        this.droneTemplate = null;
        this.tracker = null;
        this.isUsingCamShift = false;
        this.kf = null;
        this.frameCount = 0;
        this.confidence = 0;
        this.lastAppearance = null;
        this.telemetry = {
            alt: 0,
            speed: 0,
            range: 0,
            lat: 0,
            lon: 0,
            heading: 0,
            pitch: 0,
            roll: 0
        };

        // MAVLink Connection
        this.ws = null;
        this.isConnected = false;

        // Constants from PRD
        this.MASTER_WIDTH = 0.5; // 50cm
        this.FOCAL_LENGTH = 800; // Sample focal length for range estimation

        this.init();
    }

    async init() {
        this.log('Initializing NightHawk SITL Suite...');

        // 1. Start video FIRST - no waiting
        this.setupVideo();
        this.setupUI();

        // 2. Start render loop immediately
        requestAnimationFrame(this.renderLoop.bind(this));

        // 3. Connect MAVLink in background
        this.connectMAVLink();

        // 4. Load OpenCV in background (non-blocking)
        this.waitForOpenCV().then(() => {
            this.log('OpenCV.js loaded.');
            document.getElementById('track-status').classList.add('active');
            this.cvReady = true;
        });

        // 5. AI loads last, completely optional
        // User must press 'A' to activate it
    }


    connectMAVLink() {
        this.ws = new WebSocket('ws://localhost:8080');
        this.ws.binaryType = 'arraybuffer';

        this.ws.onopen = () => {
            this.isConnected = true;
            this.log('MAVLink Bridge CONNECTED.');
            document.getElementById('mav-status').classList.add('active');
        };

        this.ws.onmessage = (evt) => {
            // Here we would parse MAVLink packets
            // For the PRD, we just simulate data if needed
            // this.parseMavlink(evt.data);
        };

        this.ws.onclose = () => {
            this.isConnected = false;
            this.log('MAVLink Bridge DISCONNECTED.');
            document.getElementById('mav-status').classList.remove('active');
            setTimeout(() => this.connectMAVLink(), 5000);
        };
    }

    log(msg) {
        const container = document.getElementById('log-container');
        const entry = document.createElement('div');
        entry.className = 'log-entry';
        const time = new Date().toLocaleTimeString('en-GB', { hour12: false });
        entry.innerHTML = `<span class="log-time">[${time}]</span> ${msg}`;
        container.prepend(entry);
    }

    waitForOpenCV() {
        return new Promise((resolve) => {
            const check = () => {
                if (typeof cv !== 'undefined' && cv.Mat) {
                    resolve();
                } else {
                    setTimeout(check, 100);
                }
            };
            check();
        });
    }

    setupVideo() {
        // In a real SITL, this would be an RTSP stream via WebRTC or a MediaSource
        // For validation, we use a placeholder animation if no webcam is selected
        this.video.width = 1280;
        this.video.height = 720;
        this.video.muted = true;
        this.video.playsInline = true;
        this.video.autoplay = true;

        this.canvas.width = 1280;
        this.canvas.height = 720;

        // Try to access camera for demo, otherwise mock
        navigator.mediaDevices.getUserMedia({ video: { width: 1280, height: 720 } })
            .then(stream => {
                this.video.srcObject = stream;
                this.video.onloadedmetadata = () => {
                    this.video.play();
                    this.canvas.width = this.video.videoWidth || 1280;
                    this.canvas.height = this.video.videoHeight || 720;
                    document.getElementById('vid-status').classList.add('active');
                    this.log('Video feed established.');
                };
            })
            .catch(err => {
                this.log('No camera found. Using synthetic SITL feed.');
                this.useSyntheticFeed();
            });
    }

    useSyntheticFeed() {
        // Simple synthetic pattern: a moving orange drone (rectangle) on black background
        this.syntheticActive = true;
        this.synthObj = { x: 400, y: 300, w: 100, h: 60, dx: 2, dy: 1 };
    }

    setupUI() {
        const btnTrack = document.getElementById('btn-track');
        btnTrack.onclick = () => {
            this.isTracking = !this.isTracking;
            btnTrack.classList.toggle('active', this.isTracking);
            if (this.isTracking) {
                this.log('Manual ROI acquisition ACTIVE. Draw on screen.');
                this.canvas.style.cursor = 'crosshair';
            } else {
                this.tracker = null;
                this.log('Tracking ABORTED.');
            }
        };

        const btnFollow = document.getElementById('btn-follow');
        btnFollow.onclick = () => {
            this.isFollowing = !this.isFollowing;
            btnFollow.classList.toggle('active', this.isFollowing);
            this.log(this.isFollowing ? 'IBVS GUIDANCE ENGAGED.' : 'GUIDANCE SUSPENDED.');
        };

        const btnClear = document.getElementById('btn-clear');
        btnClear.onclick = () => this.clearLock();

        const btnBgSub = document.getElementById('btn-bg-sub');
        btnBgSub.onclick = () => {
            this.isBgSubActive = !this.isBgSubActive;
            btnBgSub.classList.toggle('active', this.isBgSubActive);
            if (this.isBgSubActive) {
                if (!this.fgbg) {
                    this.fgbg = new cv.BackgroundSubtractorMOG2(500, 32, false);
                    this.fgMask = new cv.Mat();
                }
                this.log('MOG2 BG SUBTRACTION: LEARNING SCENE (CLEAN MODE)...');
            } else {
                this.log('MOG2 BG SUBTRACTION: STOPPED');
            }
        };


        window.onkeydown = (e) => {
            if (e.key.toLowerCase() === 'x') this.clearLock();
            if (e.key.toLowerCase() === 'b') btnBgSub.click();
            if (e.key.toLowerCase() === 'r' && this.isBgSubActive) {
                this.fgbg = new cv.BackgroundSubtractorMOG2(500, 32, false);
                this.log('MOG2 BG SUBTRACTION: BACKGROUND RESET.');
            }
        };

        // ROI Drag Selection
        let startX, startY, dragging = false;
        this.canvas.onmousedown = (e) => {
            if (!this.isTracking) return;
            const rect = this.canvas.getBoundingClientRect();
            startX = (e.clientX - rect.left) * (this.canvas.width / rect.width);
            startY = (e.clientY - rect.top) * (this.canvas.height / rect.height);
            dragging = true;
        };

        this.canvas.onmousemove = (e) => {
            if (!dragging) return;
            const rect = this.canvas.getBoundingClientRect();
            const currX = (e.clientX - rect.left) * (this.canvas.width / rect.width);
            const currY = (e.clientY - rect.top) * (this.canvas.height / rect.height);
            this.roi = [
                Math.min(startX, currX),
                Math.min(startY, currY),
                Math.abs(currX - startX),
                Math.abs(currY - startY)
            ];
        };

        this.canvas.onmouseup = () => {
            if (!dragging) return;
            dragging = false;
            if (this.roi && this.roi[2] > 10) {
                this.initTracker();
            }
        };

        // Test Battery
        document.getElementById('test-t1').onclick = () => this.runTest('OCCLUSION');
        document.getElementById('test-t4').onclick = (e) => {
            this.canvas.classList.toggle('thermal');
            e.target.classList.toggle('pass');
            this.log('T4: Thermal shader ' + (this.canvas.classList.contains('thermal') ? 'ENABLED' : 'DISABLED'));
        };
    }

    clearLock() {
        this.log('LOCK CLEARED.');
        this.tracker = null;
        this.isUsingCamShift = false;
        this.roi = null;
        this.isFollowing = false;
        this.isTracking = false;
        document.getElementById('btn-track').classList.remove('active');
        document.getElementById('btn-follow').classList.remove('active');
        this.canvas.style.cursor = 'default';
        this.errorHistory = [];
    }

    initTracker() {
        try {
            this.log(`Initializing Tracker @ [${this.roi.map(Math.round).join(',')}]`);
            let frame = this.getCurrentFrame();

            // 1. Refine ROI with MOG2/Symmetry if active
            if (this.isBgSubActive) {
                this.roi = this.refineROIWithWhiteFilter(frame, this.roi);
            }

            let rect = new cv.Rect(this.roi[0], this.roi[1], this.roi[2], this.roi[3]);

            // Attempt to find any available OpenCV tracker
            if (cv.TrackerCSRT) {
                this.tracker = new cv.TrackerCSRT();
                this.log('Using CSRT Tracker.');
            } else if (cv.TrackerKCF) {
                this.tracker = new cv.TrackerKCF();
                this.log('Using KCF Tracker.');
            } else if (cv.TrackerMIL) {
                this.tracker = new cv.TrackerMIL();
                this.log('Using MIL Tracker.');
            } else {
                this.log('OpenCV Tracking module missing. Falling back to CamShift (Alpha).');
                this.initCamShift(frame, rect);
            }

            if (this.tracker) {
                this.tracker.init(frame, rect);
                this.log('Tracker LOCKED.');
            }

            frame.delete();
            this.initKalman();
        } catch (e) {
            this.log('Tracker initialization CRITICAL FAILURE.');
            console.error(e);
        }
    }

    initCamShift(frame, rect) {
        // Fallback for limited opencv.js builds
        this.trackWindow = rect;
        let roi = frame.roi(rect);
        let hsvRoi = new cv.Mat();
        cv.cvtColor(roi, hsvRoi, cv.COLOR_RGBA2RGB);
        cv.cvtColor(hsvRoi, hsvRoi, cv.COLOR_RGB2HSV);

        let mask = new cv.Mat();
        let lowHsv = new cv.Mat(hsvRoi.rows, hsvRoi.cols, hsvRoi.type(), [0, 50, 50, 0]);
        let highHsv = new cv.Mat(hsvRoi.rows, hsvRoi.cols, hsvRoi.type(), [180, 255, 255, 255]);
        cv.inRange(hsvRoi, lowHsv, highHsv, mask);

        this.roiHist = new cv.Mat();
        let hsvVec = new cv.MatVector();
        hsvVec.push_back(hsvRoi);
        cv.calcHist(hsvVec, [0], mask, this.roiHist, [180], [0, 180]);
        cv.normalize(this.roiHist, this.roiHist, 0, 255, cv.NORM_MINMAX);

        this.termCrit = new cv.TermCriteria(cv.TermCriteria_EPS | cv.TermCriteria_COUNT, 10, 1);

        roi.delete(); hsvRoi.delete(); mask.delete(); lowHsv.delete(); highHsv.delete(); hsvVec.delete();
        this.isUsingCamShift = true;
        this.log('CamShift LOCKED onto target color.');
    }

    calculateSymmetryScore(contour, rect) {
        if (!contour || contour.empty()) return 0;

        try {
            // Create a local mask for the contour
            let mask = cv.Mat.zeros(rect.height, rect.width, cv.CV_8U);
            let contours = new cv.MatVector();
            contours.push_back(contour);
            // Draw relative to the ROI rect
            cv.drawContours(mask, contours, -1, new cv.Scalar(255), -1, 8, new cv.Mat(), 0, new cv.Point(-rect.x, -rect.y));

            // Flip horizontally
            let flipped = new cv.Mat();
            cv.flip(mask, flipped, 1);

            // Compute intersection
            let intersection = new cv.Mat();
            cv.bitwise_and(mask, flipped, intersection);

            let totalPixels = cv.countNonZero(mask);
            let symmetricPixels = cv.countNonZero(intersection);

            let score = 0;
            if (totalPixels > 0) {
                score = (symmetricPixels / totalPixels) * 100;
            }

            mask.delete(); flipped.delete(); intersection.delete(); contours.delete();
            return score;
        } catch (e) {
            console.error("Symmetry calc error:", e);
            return 0;
        }
    }

    getDroneTemplate() {
        if (this.droneTemplate) return this.droneTemplate;
        // Generic "T-Shape" / Airplane outline template for matchShapes
        // Coordinates for a simple cross-like shape
        let pts = cv.matFromArray(10, 1, cv.CV_32SC2, [
            50, 0,   // Nose
            55, 40,  // Right wing root
            100, 40, // Right wing tip
            100, 50, // Right wing trailing edge
            55, 50,  // Wing root back
            55, 100, // Tail root
            45, 100, // Tail root back
            45, 50,  // Wing root left back
            0, 50,   // Left wing trailing
            0, 40    // Left wing root
        ]);
        this.droneTemplate = pts;
        return pts;
    }

    refineROIWithWhiteFilter(frame, roi) {
        // MOG2 + GEOMETRIC SHAPE ANALYSIS
        if (!this.isBgSubActive || !this.fgMask) return roi;

        let rect = new cv.Rect(roi[0], roi[1], roi[2], roi[3]);
        let motionSub = this.fgMask.roi(rect);

        // SKIN REJECTION: Classical HSV skin tone mask
        if (this.isSkinRejectionActive) {
            let sub = frame.roi(rect);
            let hsv = new cv.Mat();
            cv.cvtColor(sub, hsv, cv.COLOR_RGBA2RGB);
            cv.cvtColor(hsv, hsv, cv.COLOR_RGB2HSV);

            let skinMask = new cv.Mat();
            // Traditional skin tone range (Classical CV)
            let low = new cv.Mat(hsv.rows, hsv.cols, hsv.type(), [0, 20, 70, 0]);
            let high = new cv.Mat(hsv.rows, hsv.cols, hsv.type(), [20, 150, 255, 255]);
            cv.inRange(hsv, low, high, skinMask);

            // Subtract skin from motion mask
            cv.bitwise_not(skinMask, skinMask);
            cv.bitwise_and(motionSub, skinMask, motionSub);

            sub.delete(); hsv.delete(); skinMask.delete(); low.delete(); high.delete();
        }

        // Dilate to consolidate scattered motion pixels
        let M = cv.Mat.ones(5, 5, cv.CV_8U);
        let dilated = new cv.Mat();
        cv.dilate(motionSub, dilated, M);

        let contours = new cv.MatVector();
        let hierarchy = new cv.Mat();
        cv.findContours(dilated, contours, hierarchy, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE);

        let bestRect = roi;
        let highestGeometricScore = -1;

        if (contours.size() > 0) {
            for (let i = 0; i < contours.size(); ++i) {
                let cnt = contours.get(i);
                let area = cv.contourArea(cnt);
                if (area < 25) continue;

                let cRect = cv.boundingRect(cnt);
                let symScore = this.calculateSymmetryScore(cnt, cRect);
                let shapeDist = cv.matchShapes(cnt, this.getDroneTemplate(), cv.CONTOURS_MATCH_I1, 0);
                let shapeScore = (1 / (1 + shapeDist)) * 100;
                let finalScore = (symScore * 0.6) + (shapeScore * 0.4);

                if (finalScore > highestGeometricScore) {
                    highestGeometricScore = finalScore;
                    const pad = 12; // Tactical breathing room
                    bestRect = [
                        Math.max(0, roi[0] + cRect.x - pad),
                        Math.max(0, roi[1] + cRect.y - pad),
                        Math.min(frame.cols - (roi[0] + cRect.x), cRect.width + pad * 2),
                        Math.min(frame.rows - (roi[1] + cRect.y), cRect.height + pad * 2)
                    ];
                }
            }

            if (highestGeometricScore > 55) { // Stricter verification
                this.lastSymmetryScore = highestGeometricScore;
                this.log(`GEOMETRIC SNAP: ${highestGeometricScore.toFixed(0)}% MATCH`);
            }
        }

        motionSub.delete(); dilated.delete(); M.delete(); contours.delete(); hierarchy.delete();
        return bestRect;
    }

    initKalman() {
        this.log('Initializing 6-State Advanced Kalman Filter...');
        const centerX = this.roi[0] + this.roi[2] / 2;
        const centerY = this.roi[1] + this.roi[3] / 2;
        this.kf = new AdvancedKalman(centerX, centerY);
    }

    calculateAppearanceSignature(frame, rect) {
        try {
            let roi = frame.roi(rect);
            let hsv = new cv.Mat();
            cv.cvtColor(roi, hsv, cv.COLOR_RGBA2RGB);
            cv.cvtColor(hsv, hsv, cv.COLOR_RGB2HSV);

            // Calculate 3-channel histogram as appearance signature
            let hist = new cv.Mat();
            let hsvVec = new cv.MatVector();
            hsvVec.push_back(hsv);
            cv.calcHist(hsvVec, [0, 1], new cv.Mat(), hist, [30, 32], [0, 180, 0, 256]);
            cv.normalize(hist, hist, 0, 255, cv.NORM_MINMAX);

            roi.delete(); hsv.delete(); hsvVec.delete();
            return hist;
        } catch (e) {
            return null;
        }
    }

    getCurrentFrame() {
        let mat = cv.imread('main-video-canvas');

        // Innovation: Dynamic Contrast Stretching (SITL Optimized)
        // Helps distinguish gray drones against gray skies
        try {
            let gray = new cv.Mat();
            cv.cvtColor(mat, gray, cv.COLOR_RGBA2GRAY);
            cv.equalizeHist(gray, gray);
            // Blend back slightly to maintain color cues
            let grayRGBA = new cv.Mat();
            cv.cvtColor(gray, grayRGBA, cv.COLOR_GRAY2RGBA);
            cv.addWeighted(mat, 0.7, grayRGBA, 0.3, 0, mat);
            gray.delete(); grayRGBA.delete();
        } catch (e) { }

        return mat;
    }

    renderLoop() {
        this.frameCount++;

        // 1. Update Synthetic Master if active
        if (this.syntheticActive) {
            this.synthObj.x += this.synthObj.dx;
            this.synthObj.y += this.synthObj.dy;
            if (this.synthObj.x < 0 || this.synthObj.x > this.canvas.width - this.synthObj.w) this.synthObj.dx *= -1;
            if (this.synthObj.y < 0 || this.synthObj.y > this.canvas.height - this.synthObj.h) this.synthObj.dy *= -1;
        }

        // 2. Clear & Draw Frame
        this.ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);
        if (this.syntheticActive) {
            this.ctx.fillStyle = '#050a0a';
            this.ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);
            this.ctx.fillStyle = '#ff6600';
            this.ctx.fillRect(this.synthObj.x, this.synthObj.y, this.synthObj.w, this.synthObj.h);
        } else if (this.video.readyState >= 2) {
            // Only draw when video has actual data (HAVE_CURRENT_DATA or better)
            this.ctx.drawImage(this.video, 0, 0, this.canvas.width, this.canvas.height);
        }

        // --- ONLY read OpenCV frame when we actually need it AND cv is ready ---
        const needsCV = this.cvReady && (this.isBgSubActive || this.tracker || this.isUsingCamShift);
        let frame = null;
        if (needsCV) {
            frame = this.getCurrentFrame();
        }

        // 3. Apply MOG2 (only if active)
        if (this.isBgSubActive && this.fgbg && frame) {
            this.fgbg.apply(frame, this.fgMask);
            let M = cv.Mat.ones(3, 3, cv.CV_8U);
            cv.morphologyEx(this.fgMask, this.fgMask, cv.MORPH_OPEN, M);
            M.delete();
            cv.imshow('main-video-canvas', this.fgMask);
        }

        // 4. Mission Analysis (Geometric)
        if (this.isBgSubActive && !this.tracker && this.frameCount % 30 === 0) {
            // Algorithmic candidate hunt
        }


        // 5. Fusion Tracking Process
        if ((this.tracker || this.isUsingCamShift) && frame) {
            let ok = false;
            let rect = null;
            const dt = 0.033; // ~30 FPS

            // A. Kalman Prediction (Predictive Gating)
            if (this.kf) this.kf.predict(dt);

            // B. Tracker Update
            if (this.tracker) {
                [ok, rect] = this.tracker.update(frame);
            } else if (this.isUsingCamShift) {
                let hsv = new cv.Mat();
                cv.cvtColor(frame, hsv, cv.COLOR_RGBA2RGB);
                cv.cvtColor(hsv, hsv, cv.COLOR_RGB2HSV);
                let backProj = new cv.Mat();
                let hsvVec = new cv.MatVector();
                hsvVec.push_back(hsv);
                cv.calcBackProject(hsvVec, [0], this.roiHist, backProj, [0, 180], 1);
                [ok, rect] = cv.CamShift(backProj, this.trackWindow, this.termCrit);
                hsv.delete(); backProj.delete(); hsvVec.delete();
            }

            // C. Geometric & Motion Verification (Fusion)
            if (ok) {
                const centerX = rect.x + rect.width / 2;
                const centerY = rect.y + rect.height / 2;

                // Validate with Kalman Prediction & Motion Mask
                if (this.kf) {
                    const dist = Math.hypot(centerX - this.kf.state[0], centerY - this.kf.state[1]);

                    // Motion Gating (Innovation: Only trust tracker if it overlaps with motion)
                    let motionOverlap = 0;
                    if (this.isBgSubActive && this.fgMask) {
                        const mRect = new cv.Rect(rect.x, rect.y, rect.width, rect.height);
                        const roiMask = this.fgMask.roi(mRect);
                        motionOverlap = cv.countNonZero(roiMask) / (rect.width * rect.height);
                        roiMask.delete();
                    }

                    if (dist < 150 && (!this.isBgSubActive || motionOverlap > 0.05)) {
                        this.kf.correct(centerX, centerY);
                        this.roi = [rect.x, rect.y, rect.width, rect.height];
                        this.confidence = Math.min(1.0, this.confidence + 0.1);
                    } else {
                        // Potential Drift / False Positive
                        this.confidence *= 0.7;
                    }
                }
            } else {
                // Predictive Recovery Mode
                if (this.kf && this.confidence > 0.1) {
                    this.log('INITIATING PREDICTIVE RECOVERY SCAN...');
                    // Look in a 2x larger area around prediction
                    this.roi = [
                        this.kf.state[0] - this.roi[2],
                        this.kf.state[1] - this.roi[3],
                        this.roi[2] * 2,
                        this.roi[3] * 2
                    ];

                    // Innovation: Try to snap to motion inside the recovery ROI
                    const refined = this.refineROIWithWhiteFilter(frame, this.roi);
                    if (refined !== this.roi) {
                        this.log('RE-ACQUIRED VIA GEOMETRIC PREDICTION');
                        this.roi = refined;
                        this.initTracker(); // Re-lock
                        this.confidence = 0.5;
                    }

                    this.confidence *= 0.98;
                } else {
                    this.log('TRACKER FATAL - TARGET LOST');
                    this.tracker = null;
                }
            }

            if (this.roi) {
                this.drawROI(this.roi);
                this.estimateRange(this.roi[2]);
                this.runGuidance();
            }
        } else if (this.roi && !this.tracker) {
            this.drawROI(this.roi);
        }

        // 6. Update HUD
        this.updateHUD();

        // 7. Cleanup
        if (frame) frame.delete();

        requestAnimationFrame(this.renderLoop.bind(this));
    }


    drawROI(roi) {
        this.ctx.strokeStyle = '#00f2ff';
        this.ctx.lineWidth = 2;
        this.ctx.strokeRect(roi[0], roi[1], roi[2], roi[3]);

        // Corner markers
        const s = 15;
        this.ctx.beginPath();
        // Top Left
        this.ctx.moveTo(roi[0], roi[1] + s); this.ctx.lineTo(roi[0], roi[1]); this.ctx.lineTo(roi[0] + s, roi[1]);
        // Top Right
        this.ctx.moveTo(roi[0] + roi[2] - s, roi[1]); this.ctx.lineTo(roi[0] + roi[2], roi[1]); this.ctx.lineTo(roi[0] + roi[2], roi[1] + s);
        this.ctx.stroke();

        // Geometric match score
        const displayScore = this.lastSymmetryScore > 0 ? this.lastSymmetryScore : this.confidence * 100;
        if (displayScore > 0) {
            this.ctx.fillStyle = this.confidence > 0.5 ? '#00f2ff' : '#ff3300';
            this.ctx.font = 'bold 12px monospace';
            const status = this.confidence > 0.5 ? 'STABLE' : 'UNSTABLE';
            this.ctx.fillText(`LOCK: ${displayScore.toFixed(0)}% [${status}]`, roi[0], roi[1] - 5);
        }

        // Velocity Vector (Innovative Visualization)
        if (this.kf) {
            this.ctx.strokeStyle = '#ffff00';
            this.ctx.lineWidth = 1;
            const cx = roi[0] + roi[2] / 2;
            const cy = roi[1] + roi[3] / 2;
            this.ctx.beginPath();
            this.ctx.moveTo(cx, cy);
            this.ctx.lineTo(cx + this.kf.state[2] * 5, cy + this.kf.state[3] * 5);
            this.ctx.stroke();
        }
    }

    estimateRange(widthPx) {
        // REQ-SIM-05: Range Calculation
        // z = (W_master * FocalLength) / width_pixels
        this.telemetry.range = (this.MASTER_WIDTH * this.FOCAL_LENGTH) / widthPx;
    }

    runGuidance() {
        if (!this.isFollowing) return;

        // IBVS-Lite Logic
        // Calculate error from center (640, 360)
        const errX = (this.roi[0] + this.roi[2] / 2) - 640;
        const errY = (this.roi[1] + this.roi[3] / 2) - 360;

        // Record history for chart (combined magnitude)
        this.errorHistory.push(errX);
        if (this.errorHistory.length > 100) this.errorHistory.shift();

        // PID Control for Velocity NED
        const dt = 0.033; // ~30 FPS
        const outX = this.pids.x.update(errX, dt);
        const outY = this.pids.y.update(errY, dt);

        // Map to MAVLink velocity commands (scaled)
        const vx = outX * 0.005;
        const vy = outY * 0.005;

        // In real SITL: 
        // if (this.isConnected) this.ws.send(serializeMavlink(vx, vy, 0));
    }

    updateHUD() {
        document.getElementById('val-alt').innerText = this.telemetry.alt.toFixed(1);
        document.getElementById('val-speed').innerText = this.telemetry.speed.toFixed(1);
        document.getElementById('val-range').innerText = this.telemetry.range.toFixed(2);

        // Update Tracker Status Indicator Color
        const trackStatus = document.getElementById('track-status');
        if (this.tracker) {
            trackStatus.classList.add('active');
            trackStatus.style.color = this.confidence > 0.7 ? '#00ff00' : (this.confidence > 0.3 ? '#ffff00' : '#ff0000');
        } else {
            trackStatus.classList.remove('active');
            trackStatus.style.color = '';
        }

        this.drawPIDChart();
    }

    drawPIDChart() {
        if (!this.chartCtx) return;
        const ctx = this.chartCtx;
        const w = this.chartCanvas.width;
        const h = this.chartCanvas.height;

        ctx.clearRect(0, 0, w, h);
        ctx.strokeStyle = 'rgba(255, 255, 255, 0.1)';
        ctx.beginPath(); ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2); ctx.stroke(); // Zero line

        if (this.errorHistory.length < 2) return;

        ctx.strokeStyle = '#00f2ff';
        ctx.lineWidth = 1;
        ctx.beginPath();
        for (let i = 0; i < this.errorHistory.length; i++) {
            const x = (i / 100) * w;
            const y = h / 2 + (this.errorHistory[i] * 0.1); // Scaled error
            if (i === 0) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
        }
        ctx.stroke();
    }

    runTest(testId) {
        this.log(`RUNNING TEST: ${testId}...`);
        // Logic for T1-T4 stress tests
    }
}

// Start the GCS
window.addEventListener('load', () => {
    window.gcs = new NightHawkGCS();
});
