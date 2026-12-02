package org.firstinspires.ftc.teamcode.grobo.opmodes.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/*
 * BETA AUTO: ΑΥΤΟΜΑΤΟ ΤΕΣΤ SHOOTER (ΧΩΡΙΣ GAMEPAD, ΧΩΡΙΣ FEEDER)
 * =================================================================
 * Χρειάζεται μόνο το μοτέρ "shooter". Πατάτε INIT και START.
 * Στο τέλος τα αποτελέσματα ΜΕΝΟΥΝ στην οθόνη μέχρι να πατήσετε STOP.
 *
 * ΦΑΣΗ 1 - POWER (setPower):
 *   Δοκιμάζει power 0.2 ... 1.0 για 3 δευτ. το καθένα και καταγράφει τα RPM.
 *
 * ΦΑΣΗ 2 - SPIN-UP (setVelocity):
 *   Μετράει σε πόσο χρόνο ο τροχός φτάνει από 0 στο TARGET_RPM.
 *
 * ΦΑΣΗ 3 - ΒΟΛΕΣ (setVelocity):
 *   Όταν εμφανιστεί "ΕΤΟΙΜΟΣ - ΡΙΞΤΕ", σπρώξτε ένα στοιχείο στον τροχό.
 *   Το πρόγραμμα ΚΑΤΑΛΑΒΑΙΝΕΙ ΜΟΝΟ ΤΟΥ τη βολή από την πτώση των στροφών
 *   και καταγράφει: πόσο έπεσαν οι στροφές + σε πόσο χρόνο επανήλθαν.
 *
 */
@TeleOp(name = "RPM - RPM Tester", group = "Beta")
public class RPM extends LinearOpMode {

    static final double TICKS_PER_REV = 28;
    static final double TARGET_RPM = 3500;
    static final double RPM_TOLERANCE = 100;   // "έτοιμος" = ±100 RPM από τον στόχο
    static final double SHOT_DETECT = 200;     // πτώση πάνω από 200 RPM = "έγινε βολή"
    static final int    SHOTS = 5;
    static final double SHOT_TIMEOUT = 20;     // δευτ. αναμονής για κάθε βολή
    static final double[] POWERS = {0.2, 0.4, 0.6, 0.8, 1.0};
    // Το F υπολογίζεται ΑΥΤΟΜΑΤΑ από τη Φάση 1. Το P = P_RATIO × F.
    static final double P_RATIO = 0.3;

    DcMotorEx motor;

    double rpm()   { return motor.getVelocity() / TICKS_PER_REV * 60.0; }
    double volts() { return hardwareMap.voltageSensor.iterator().next().getVoltage(); }
    boolean ready(){ return Math.abs(rpm() - TARGET_RPM) < RPM_TOLERANCE; }

    @Override
    public void runOpMode() {
        motor = hardwareMap.get(DcMotorEx.class, "ShooterPollen");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);   // <-- ΝΕΑ ΓΡΑΜΜΗ
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        double[] powerRpm = new double[POWERS.length];
        double[] shotMinRpm = new double[SHOTS];
        double[] shotRecovery = new double[SHOTS];
        boolean[] shotDone = new boolean[SHOTS];
        double spinUpTime = -1;

        telemetry.addLine("Έτοιμο. Πατήστε START.");
        telemetry.addLine("Ετοιμάστε στοιχεία και ένα ραβδάκι ή ράμπα.");
        telemetry.update();
        waitForStart();
        double startVolts = volts();
        ElapsedTime t = new ElapsedTime();

        // ================= ΦΑΣΗ 1: setPower =================
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        for (int i = 0; i < POWERS.length && opModeIsActive(); i++) {
            motor.setPower(POWERS[i]);
            t.reset();
            while (opModeIsActive() && t.seconds() < 5.0) {
                telemetry.addLine("ΦΑΣΗ 1: power -> RPM");
                telemetry.addData("Power", "%.1f", POWERS[i]);
                telemetry.addData("RPM", "%.0f", rpm());
                telemetry.update();
            }
            powerRpm[i] = rpm();
        }

        // Σταματάμε και περιμένουμε να ακινητοποιηθεί ο τροχός
        motor.setPower(0);
        while (opModeIsActive() && rpm() > 50) {
            telemetry.addLine("Περιμένω να σταματήσει ο τροχός...");
            telemetry.addData("RPM", "%.0f", rpm());
            telemetry.update();
        }

        // ================= ΥΠΟΛΟΓΙΣΜΟΣ F από τη Φάση 1 =================
        // F = πόση "ισχύ" (στην κλίμακα 0-32767) χρειάζεται ανά 1 tick/s.
        // Παίρνουμε τη μέτρηση με RPM πιο κοντά στον στόχο:
        //   F = 32767 × power ÷ (ticks/s σε αυτό το power)
        int best = 0;
        for (int i = 1; i < POWERS.length; i++) {
            if (Math.abs(powerRpm[i] - TARGET_RPM) < Math.abs(powerRpm[best] - TARGET_RPM)) best = i;
        }
        double bestTps = powerRpm[best] / 60.0 * TICKS_PER_REV;
        double fAuto = bestTps > 0 ? 32767.0 * POWERS[best] / bestTps : 11.7;
        double pAuto = P_RATIO * fAuto;
        boolean targetTooHigh = TARGET_RPM > 0.85 * powerRpm[POWERS.length - 1];

        // ================= ΦΑΣΗ 2: spin-up =================
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(pAuto, 0, 0, fAuto));
        motor.setVelocity(TARGET_RPM / 60.0 * TICKS_PER_REV);
        t.reset();
        while (opModeIsActive() && t.seconds() < 10) {
            if (ready()) { spinUpTime = t.seconds(); break; }
            telemetry.addLine("ΦΑΣΗ 2: spin-up");
            telemetry.addData("F / P (αυτόματα)", "%.2f / %.2f", fAuto, pAuto);
            telemetry.addData("RPM", "%.0f / %.0f", rpm(), TARGET_RPM);
            telemetry.addData("Χρόνος", "%.2f s", t.seconds());
            telemetry.update();
        }

        double steadyRpm = rpm();   // πού σταθεροποιήθηκε στο τέλος του spin-up

        // ================= ΦΑΣΗ 3: βολές =================
        // Αν δεν έφτασε ποτέ τον στόχο, δεν έχει νόημα να κάνουμε βολές
        boolean phase3 = spinUpTime >= 0;
        for (int s = 0; s < SHOTS && opModeIsActive() && phase3; s++) {

            // 1. Περιμένουμε σταθερά έτοιμο για 0,5 δευτ. (το πολύ 10 δευτ.)
            ElapsedTime stable = new ElapsedTime();
            ElapsedTime limit = new ElapsedTime();
            boolean stabilized = false;
            while (opModeIsActive() && limit.seconds() < 10) {
                if (!ready()) stable.reset();
                if (stable.seconds() > 0.5) { stabilized = true; break; }
                telemetry.addLine("ΦΑΣΗ 3: σταθεροποίηση...");
                telemetry.addData("RPM", "%.0f / %.0f", rpm(), TARGET_RPM);
                telemetry.update();
            }
            if (!stabilized) break;   // δεν σταθεροποιήθηκε -> σταματάμε τις βολές

            // 2. Περιμένουμε τη βολή (ανίχνευση πτώσης στροφών)
            ElapsedTime waiting = new ElapsedTime();
            boolean detected = false;
            while (opModeIsActive() && waiting.seconds() < SHOT_TIMEOUT) {
                if (rpm() < TARGET_RPM - SHOT_DETECT) { detected = true; break; }
                telemetry.addLine(">>> ΕΤΟΙΜΟΣ - ΡΙΞΤΕ ΣΤΟΙΧΕΙΟ <<<");
                telemetry.addData("Βολή", "%d / %d", s + 1, SHOTS);
                telemetry.addData("RPM", "%.0f", rpm());
                telemetry.addData("Χρόνος που απομένει", "%.0f s", SHOT_TIMEOUT - waiting.seconds());
                telemetry.update();
            }
            if (!detected) continue;   // δεν έγινε βολή μέσα στον χρόνο -> επόμενη

            // 3. Παρακολουθούμε 2 δευτ.: χαμηλότερο RPM + χρόνος επαναφοράς
            ElapsedTime shot = new ElapsedTime();
            double minRpm = rpm();
            double recovery = -1;
            while (opModeIsActive() && shot.seconds() < 2.0) {
                double r = rpm();
                minRpm = Math.min(minRpm, r);
                if (recovery < 0 && Math.abs(r - TARGET_RPM) < RPM_TOLERANCE) {
                    recovery = shot.seconds();
                }
                telemetry.addLine("ΒΟΛΗ! Μετράω...");
                telemetry.addData("RPM", "%.0f", r);
                telemetry.update();
            }
            shotMinRpm[s] = minRpm;
            shotRecovery[s] = recovery;
            shotDone[s] = true;
        }
        motor.setVelocity(0);

        // ================= ΑΠΟΤΕΛΕΣΜΑΤΑ =================
        while (opModeIsActive()) {
            telemetry.addData("Μπαταρία στην αρχή", "%.2f V", startVolts);
            telemetry.addLine("--- ΦΑΣΗ 1: setPower ---");
            for (int i = 0; i < POWERS.length; i++) {
                telemetry.addData(String.format("power %.1f", POWERS[i]), "%.0f RPM", powerRpm[i]);
            }
            telemetry.addLine(String.format("--- ΦΑΣΗ 2: spin-up σε %.0f RPM ---", TARGET_RPM));
            telemetry.addData("F / P που χρησιμοποιήθηκαν", "%.2f / %.2f", fAuto, pAuto);
            telemetry.addData("Χρόνος", spinUpTime < 0 ? "ΔΕΝ ΕΦΤΑΣΕ" : String.format("%.2f s", spinUpTime));
            if (spinUpTime < 0) {
                telemetry.addData("Σταθεροποιήθηκε στα", "%.0f RPM", steadyRpm);
                if (targetTooHigh) telemetry.addLine("! Στόχος πολύ κοντά στο μέγιστο (power 1.0)");
                else telemetry.addLine("! Δοκιμάστε μεγαλύτερο P_RATIO (π.χ. 0.5)");
            }
            telemetry.addLine("--- ΦΑΣΗ 3: βολές ---");
            for (int s = 0; s < SHOTS; s++) {
                if (!shotDone[s]) {
                    telemetry.addData("Βολή " + (s + 1), "δεν έγινε");
                } else {
                    telemetry.addData("Βολή " + (s + 1), "χαμηλότερο %.0f (−%.0f) | επαναφορά %s",
                            shotMinRpm[s], TARGET_RPM - shotMinRpm[s],
                            shotRecovery[s] < 0 ? "> 2 s" : String.format("%.2f s", shotRecovery[s]));
                }
            }
            telemetry.addLine("Γράψτε τα αποτελέσματα και πατήστε STOP.");
            telemetry.update();
        }
    }
}