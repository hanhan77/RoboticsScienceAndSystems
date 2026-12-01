// Offline encoder experiments. A separate robot keeps the maze run independent.
class MeasurementExport {
  final RobotSimulation_c robot;
  final int stepMs;

  MeasurementExport(RobotSimulation_c source, int stepMs) {
    robot = new RobotSimulation_c(source.wheelRadiusMm, source.wheelSeparationMm, null, 0, 0);
    this.stepMs = stepMs;
  }

  void advance(int durationMs) {
    for (int elapsed = 0; elapsed < durationMs; elapsed += stepMs) {
      int dt = min(stepMs, durationMs - elapsed);
      robot.updatePhysics(dt);
      robot.advanceTime(dt);
    }
  }

  void deadband(PrintWriter out) {
    out.println("record,trial,pwm,phase,t_ms,dt_ms,left_count,right_count,delta_left,delta_right,v_left_mm_s,v_right_mm_s,v_robot_mm_s,omega_rad_s");
    int trial = 0;
    for (int pwm = -30; pwm <= 30; pwm += 2) {
      for (int repeat = 0; repeat < 3; repeat++) {
        trial++;
        robot.setMotorPWM(0, 0);
        advance(1500);
        robot.setMotorPWM(pwm, pwm);
        for (int sample = 0; sample < 10; sample++) {
          int leftBefore = round(robot.odometry.encoders.left);
          int rightBefore = round(robot.odometry.encoders.right);
          advance(500);
          int left = round(robot.odometry.encoders.left);
          int right = round(robot.odometry.encoders.right);
          float scale = robot.odometry.mmPerEncoderCount * 2; // 500 ms interval
          float vl = (left - leftBefore) * scale;
          float vr = (right - rightBefore) * scale;
          out.println("DB," + trial + "," + pwm + "," + (sample < 2 ? "settle" : "measure")
            + "," + robot.getMillis() + ",500," + left + "," + right + "," + (left-leftBefore)
            + "," + (right-rightBefore) + "," + vl + "," + vr + "," + (vl+vr)/2
            + "," + (vr-vl)/robot.wheelSeparationMm);
        }
        robot.setMotorPWM(0, 0);
        out.println("DB," + trial + "," + pwm + ",end," + robot.getMillis() + ",0,0,0,0,0,0,0,0,0");
      }
    }
  }

  float encoderAngle() {
    int counts = round(robot.odometry.encoders.right) - round(robot.odometry.encoders.left);
    return degrees(counts * robot.odometry.mmPerEncoderCount / robot.wheelSeparationMm);
  }

  void halfTurns(PrintWriter out) {
    out.println("essai,serie,mode,pwm_nominal,statut,duree_ms,vitesse_encodeurs_deg_s,angle_coupure_deg,angle_final_deg,erreur_encodeurs_deg,vitesse_g_mm_s,vitesse_d_mm_s,ecart_d_moins_g_mm_s,ecart_abs_mm_s,pwm_g_fin,pwm_d_fin,seuil_coupure_deg,angle_apres_coupure_deg");
    int trial = 0;
    for (int series = 1; series <= 5; series++) {
      for (int pwm = 22; pwm <= 30; pwm++) {
        robot.resetForRun(0, 0, 0, 0, 0);
        robot.setBalancedTurnPWM(pwm);
        int duration = 0;
        while (encoderAngle() < 180 && duration < 5000) {
          advance(stepMs);
          duration += stepMs;
        }
        float cut = encoderAngle();
        float scale = robot.odometry.mmPerEncoderCount * 1000 / duration;
        float vl = -round(robot.odometry.encoders.left) * scale;
        float vr = round(robot.odometry.encoders.right) * scale;
        robot.setMotorPWM(0, 0);
        advance(1000);
        float end = encoderAngle();
        // The calibrated balanced-turn model takes nominal PWM. The two
        // physical feedback PWM values are unavailable, hence the empty fields.
        out.println(++trial + "," + series + ",corrige," + pwm + "," + (cut >= 180 ? "ok" : "delai_depasse")
          + "," + duration + "," + cut*1000/duration + "," + cut + "," + end + "," + (end-180)
          + "," + vl + "," + vr + "," + (vr-vl) + "," + abs(vr-vl) + ",,,180," + (end-cut));
      }
    }
  }

  void save(java.io.File folder) throws java.io.IOException {
    java.nio.file.Files.createDirectories(folder.toPath());
    try (PrintWriter db = new PrintWriter(new java.io.File(folder, "deadband_simulation.csv"), "UTF-8");
         PrintWriter turns = new PrintWriter(new java.io.File(folder, "demi_tours_simulation.csv"), "UTF-8")) {
      deadband(db);
      halfTurns(turns);
      if (db.checkError() || turns.checkError()) throw new java.io.IOException("CSV write failed");
    }
  }
}
