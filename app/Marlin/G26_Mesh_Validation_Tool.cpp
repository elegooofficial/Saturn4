#include "MarlinConfig.h"

#if ENABLED(G26_MESH_VALIDATION)

  #include "Marlin.h"
  #include "planner.h"
  #include "stepper.h"
  #include "temperature.h"
  #include "ultralcd.h"
  #include "gcode.h"
  #include "bitmap_flags.h"

  #if ENABLED(MESH_BED_LEVELING)
    #include "mesh_bed_leveling.h"
  #elif ENABLED(AUTO_BED_LEVELING_UBL)
    #include "ubl.h"
  #endif

  #define EXTRUSION_MULTIPLIER 1.0
  #define RETRACTION_MULTIPLIER 1.0
  #define PRIME_LENGTH 10.0
  #define OOZE_AMOUNT 0.3

  #define SIZE_OF_INTERSECTION_CIRCLES 5
  #define SIZE_OF_CROSSHAIRS 3

  #if SIZE_OF_CROSSHAIRS >= SIZE_OF_INTERSECTION_CIRCLES
    #error "SIZE_OF_CROSSHAIRS must be less than SIZE_OF_INTERSECTION_CIRCLES."
  #endif

  #define G26_OK false
  #define G26_ERR true

  extern Planner planner;
  #if ENABLED(ULTRA_LCD)
    extern char lcd_status_message[];
  #endif
  inline void sync_plan_position_e() { planner.set_e_position_mm(current_position[E_AXIS]); }

  static unsigned int circle_flags[16], horizontal_mesh_line_flags[16], vertical_mesh_line_flags[16], continue_with_closest = 0;
  float g26_e_axis_feedrate = 0.020,
        random_deviation = 0.0;

  static bool g26_retracted = false;

  static float g26_extrusion_multiplier,
               g26_retraction_multiplier,
               g26_layer_height,
               g26_prime_length,
               g26_x_pos, g26_y_pos;

  static int16_t g26_bed_temp,
                 g26_hotend_temp;

  static int8_t g26_prime_flag;

  #if ENABLED(NEWPANEL)

    bool user_canceled() {
      if (!is_lcd_clicked()) return false;
      lcd_setstatusPGM(PSTR("Mesh Validation Stopped."), 99);
      #if ENABLED(ULTIPANEL)
        lcd_quick_feedback();
      #endif
      wait_for_release();
      return true;
    }

    bool exit_from_g26() {
      lcd_setstatusPGM(PSTR("Leaving G26"), -1);
      wait_for_release();
      return G26_ERR;
    }

  #endif

  void G26_line_to_destination(const float &feed_rate) {
    const float save_feedrate = feedrate_mm_s;
    feedrate_mm_s = feed_rate;
    prepare_move_to_destination();
    feedrate_mm_s = save_feedrate;
  }

  void move_to(const float &rx, const float &ry, const float &z, const float &e_delta) {
    float feed_value;
    static float last_z = -999.99;

    bool has_xy_component = (rx != current_position[X_AXIS] || ry != current_position[Y_AXIS]);

    if (z != last_z) {
      last_z = z;
      feed_value = planner.max_feedrate_mm_s[Z_AXIS]/(3.0);

      destination[X_AXIS] = current_position[X_AXIS];
      destination[Y_AXIS] = current_position[Y_AXIS];
      destination[Z_AXIS] = z;
      destination[E_AXIS] = current_position[E_AXIS];

      G26_line_to_destination(feed_value);

      stepper.synchronize();
      set_destination_from_current();
    }

    feed_value = has_xy_component ? PLANNER_XY_FEEDRATE() / 10.0 : planner.max_feedrate_mm_s[E_AXIS] / 1.5;

    if (g26_debug_flag) SERIAL_ECHOLNPAIR("in move_to() feed_value for XY:", feed_value);

    destination[X_AXIS] = rx;
    destination[Y_AXIS] = ry;
    destination[E_AXIS] += e_delta;

    G26_line_to_destination(feed_value);

    stepper.synchronize();
    set_destination_from_current();
  }

  FORCE_INLINE void move_to(const float where[XYZE], const float &de) { move_to(where[X_AXIS], where[Y_AXIS], where[Z_AXIS], de); }

  void retract_filament(const float where[XYZE]) {
    if (!g26_retracted) {
      g26_retracted = true;
      move_to(where, -1.0 * g26_retraction_multiplier);
    }
  }

  void recover_filament(const float where[XYZE]) {
    if (g26_retracted) {
      move_to(where, 1.2 * g26_retraction_multiplier);
      g26_retracted = false;
    }
  }

  inline bool prime_nozzle() {

    #if ENABLED(NEWPANEL)
      float Total_Prime = 0.0;

      if (g26_prime_flag == -1) {

        lcd_external_control = true;
        lcd_setstatusPGM(PSTR("User-Controlled Prime"), 99);
        lcd_chirp();

        set_destination_from_current();

        recover_filament(destination);

        while (!is_lcd_clicked()) {
          lcd_chirp();
          destination[E_AXIS] += 0.25;
          #ifdef PREVENT_LENGTHY_EXTRUDE
            Total_Prime += 0.25;
            if (Total_Prime >= EXTRUDE_MAXLENGTH) return G26_ERR;
          #endif
          G26_line_to_destination(planner.max_feedrate_mm_s[E_AXIS] / 15.0);

          stepper.synchronize();
          set_destination_from_current();
          idle();
        }

        wait_for_release();

        strcpy_P(lcd_status_message, PSTR("Done Priming"));
        lcd_setstatusPGM(PSTR("Done Priming"), 99);
        lcd_quick_feedback();
        lcd_external_control = false;
      }
      else
    #endif
    {
      #if ENABLED(ULTRA_LCD)
        lcd_setstatusPGM(PSTR("Fixed Length Prime."), 99);
        lcd_quick_feedback();
      #endif
      set_destination_from_current();
      destination[E_AXIS] += g26_prime_length;
      G26_line_to_destination(planner.max_feedrate_mm_s[E_AXIS] / 15.0);
      stepper.synchronize();
      set_destination_from_current();
      retract_filament(destination);
    }

    return G26_OK;
  }

  mesh_index_pair find_closest_circle_to_print(const float &X, const float &Y) {
    float mx,my;
    float closest = 99999.99;
    mesh_index_pair return_val;

    return_val.x_index = return_val.y_index = -1;

    for (uint8_t i = 0; i < GRID_MAX_POINTS_X; i++) {
      for (uint8_t j = 0; j < GRID_MAX_POINTS_Y; j++) {
        if (!is_bitmap_set(circle_flags, i, j)) {

                mx = _GET_MESH_X(i);
                my = _GET_MESH_Y(j);

          float f = HYPOT(X - mx, Y - my);

          f += HYPOT(g26_x_pos - mx, g26_y_pos - my) / 15.0;
#if 0
          if (random_deviation > 1.0)
            f += random(0.0, random_deviation);
#else
            if (random_deviation > 1.0)
            {
              int16_t randData = rand()% (int)random_deviation;
              f += randData;
            }
#endif
          if (f < closest) {
            closest = f;
            return_val.x_index = i;
            return_val.y_index = j;
            return_val.distance = closest;
          }
        }
      }
    }
    bitmap_set(circle_flags, return_val.x_index, return_val.y_index);
    return return_val;
  }

  void print_line_from_here_to_there(const float &sx, const float &sy, const float &sz, const float &ex, const float &ey, const float &ez) {
    const float dx_s = current_position[X_AXIS] - sx,
                dy_s = current_position[Y_AXIS] - sy,
                dist_start = HYPOT2(dx_s, dy_s),
                dx_e = current_position[X_AXIS] - ex,
                dy_e = current_position[Y_AXIS] - ey,
                dist_end = HYPOT2(dx_e, dy_e),

                line_length = HYPOT(ex - sx, ey - sy);

    if (dist_end < dist_start && (SIZE_OF_INTERSECTION_CIRCLES) < FABS(line_length))
      return print_line_from_here_to_there(ex, ey, ez, sx, sy, sz);

    if (dist_start > 2.0) {
      retract_filament(destination);
      move_to(current_position[X_AXIS], current_position[Y_AXIS], current_position[Z_AXIS] + 0.500, 0.0);
      move_to(sx, sy, sz + 0.500, 0.0);
    }

    move_to(sx, sy, sz, 0.0);

    const float e_pos_delta = line_length * g26_e_axis_feedrate * g26_extrusion_multiplier;

    recover_filament(destination);
    move_to(ex, ey, ez, e_pos_delta);
  }

  inline bool look_for_lines_to_connect() {
    float sx, sy, ex, ey;

    for (uint8_t i = 0; i < GRID_MAX_POINTS_X; i++) {
      for (uint8_t j = 0; j < GRID_MAX_POINTS_Y; j++) {

        #if ENABLED(NEWPANEL)
          if (user_canceled()) return true;
        #endif

        if (i < GRID_MAX_POINTS_X) {

          if (is_bitmap_set(circle_flags, i, j) && is_bitmap_set(circle_flags, i + 1, j)) {
            if (!is_bitmap_set(horizontal_mesh_line_flags, i, j)) {

              sx = _GET_MESH_X(  i  ) + (SIZE_OF_INTERSECTION_CIRCLES - (SIZE_OF_CROSSHAIRS));
              ex = _GET_MESH_X(i + 1) - (SIZE_OF_INTERSECTION_CIRCLES - (SIZE_OF_CROSSHAIRS));

              sx = constrain(sx, X_MIN_POS + 1, X_MAX_POS - 1);
              sy = ey = constrain(_GET_MESH_Y(j), Y_MIN_POS + 1, Y_MAX_POS - 1);
              ex = constrain(ex, X_MIN_POS + 1, X_MAX_POS - 1);

              if (position_is_reachable(sx, sy) && position_is_reachable(ex, ey)) {

                if (g26_debug_flag) {
                  SERIAL_ECHOPAIR(" Connecting with horizontal line (sx=", sx);
                  SERIAL_ECHOPAIR(", sy=", sy);
                  SERIAL_ECHOPAIR(") -> (ex=", ex);
                  SERIAL_ECHOPAIR(", ey=", ey);
                  SERIAL_CHAR(')');
                  SERIAL_EOL();
                }
                print_line_from_here_to_there(sx, sy, g26_layer_height, ex, ey, g26_layer_height);
              }
              bitmap_set(horizontal_mesh_line_flags, i, j);
            }
          }

          if (j < GRID_MAX_POINTS_Y) {

            if (is_bitmap_set(circle_flags, i, j) && is_bitmap_set(circle_flags, i, j + 1)) {
              if (!is_bitmap_set( vertical_mesh_line_flags, i, j)) {
                sy = _GET_MESH_Y(  j  ) + (SIZE_OF_INTERSECTION_CIRCLES - (SIZE_OF_CROSSHAIRS));
                ey = _GET_MESH_Y(j + 1) - (SIZE_OF_INTERSECTION_CIRCLES - (SIZE_OF_CROSSHAIRS));

                sx = ex = constrain(_GET_MESH_X(i), X_MIN_POS + 1, X_MAX_POS - 1);
                sy = constrain(sy, Y_MIN_POS + 1, Y_MAX_POS - 1);
                ey = constrain(ey, Y_MIN_POS + 1, Y_MAX_POS - 1);

                if (position_is_reachable(sx, sy) && position_is_reachable(ex, ey)) {

                  if (g26_debug_flag) {
                    SERIAL_ECHOPAIR(" Connecting with vertical line (sx=", sx);
                    SERIAL_ECHOPAIR(", sy=", sy);
                    SERIAL_ECHOPAIR(") -> (ex=", ex);
                    SERIAL_ECHOPAIR(", ey=", ey);
                    SERIAL_CHAR(')');
                    SERIAL_EOL();

                    #if ENABLED(AUTO_BED_LEVELING_UBL)
                      debug_current_and_destination(PSTR("Connecting vertical line."));
                    #endif
                  }
                  print_line_from_here_to_there(sx, sy, g26_layer_height, ex, ey, g26_layer_height);
                }
                bitmap_set(vertical_mesh_line_flags, i, j);
              }
            }
          }
        }
      }
    }
    return false;
  }

  inline bool turn_on_heaters() {
    millis_t next = millis() + 5000UL;
    #if HAS_TEMP_BED
      #if ENABLED(ULTRA_LCD)
        if (g26_bed_temp > 25) {
          lcd_setstatusPGM(PSTR("G26 Heating Bed."), 99);
          lcd_quick_feedback();
          lcd_external_control = true;
      #endif
          thermalManager.setTargetBed(g26_bed_temp);
          while (abs(thermalManager.degBed() - g26_bed_temp) > 3) {

            #if ENABLED(NEWPANEL)
              if (is_lcd_clicked()) return exit_from_g26();
            #endif

            if (ELAPSED(millis(), next)) {
              next = millis() + 5000UL;
              thermalManager.print_heaterstates();
              SERIAL_EOL();
            }
            idle();
          }
      #if ENABLED(ULTRA_LCD)
        }
        lcd_setstatusPGM(PSTR("G26 Heating Nozzle."), 99);
        lcd_quick_feedback();
      #endif
    #endif

    thermalManager.setTargetHotend(g26_hotend_temp, 0);
    while (abs(thermalManager.degHotend(0) - g26_hotend_temp) > 3) {

      #if ENABLED(NEWPANEL)
        if (is_lcd_clicked()) return exit_from_g26();
      #endif

      if (ELAPSED(millis(), next)) {
        next = millis() + 5000UL;
        thermalManager.print_heaterstates();
        SERIAL_EOL();
      }
      idle();
    }

    #if ENABLED(ULTRA_LCD)
      lcd_reset_status();
      lcd_quick_feedback();
    #endif

    return G26_OK;
  }

  float valid_trig_angle(float d) {
    while (d > 360.0) d -= 360.0;
    while (d < 0.0) d += 360.0;
    return d;
  }

  void gcode_G26() {
    SERIAL_ECHOLNPGM("G26 command started. Waiting for heater(s).");
    float tmp, start_angle, end_angle;
    int   i, xi, yi;
    mesh_index_pair location;

    if (axis_unhomed_error()) return;

    g26_extrusion_multiplier    = EXTRUSION_MULTIPLIER;
    g26_retraction_multiplier   = RETRACTION_MULTIPLIER;
    g26_layer_height            = MESH_TEST_LAYER_HEIGHT;
    g26_prime_length            = PRIME_LENGTH;
    g26_bed_temp                = MESH_TEST_BED_TEMP;
    g26_hotend_temp             = MESH_TEST_HOTEND_TEMP;
    g26_prime_flag              = 0;

    float g26_nozzle            = MESH_TEST_NOZZLE_SIZE,
          g26_filament_diameter = DEFAULT_NOMINAL_FILAMENT_DIA,
          g26_ooze_amount       = parser.linearval('O', OOZE_AMOUNT);

    bool g26_continue_with_closest = parser.boolval('C'),
         g26_keep_heaters_on       = parser.boolval('K');

    if (parser.seenval('B')) {
      g26_bed_temp = parser.value_celsius();
      if (!WITHIN(g26_bed_temp, 15, 140)) {
        SERIAL_PROTOCOLLNPGM("?Specified bed temperature not plausible.");
        return;
      }
    }

    if (parser.seenval('L')) {
      g26_layer_height = parser.value_linear_units();
      if (!WITHIN(g26_layer_height, 0.0, 2.0)) {
        SERIAL_PROTOCOLLNPGM("?Specified layer height not plausible.");
        return;
      }
    }

    if (parser.seen('Q')) {
      if (parser.has_value()) {
        g26_retraction_multiplier = parser.value_float();
        if (!WITHIN(g26_retraction_multiplier, 0.05, 15.0)) {
          SERIAL_PROTOCOLLNPGM("?Specified Retraction Multiplier not plausible.");
          return;
        }
      }
      else {
        SERIAL_PROTOCOLLNPGM("?Retraction Multiplier must be specified.");
        return;
      }
    }

    if (parser.seenval('S')) {
      g26_nozzle = parser.value_float();
      if (!WITHIN(g26_nozzle, 0.1, 1.0)) {
        SERIAL_PROTOCOLLNPGM("?Specified nozzle size not plausible.");
        return;
      }
    }

    if (parser.seen('P')) {
      if (!parser.has_value()) {
        #if ENABLED(NEWPANEL)
          g26_prime_flag = -1;
        #else
          SERIAL_PROTOCOLLNPGM("?Prime length must be specified when not using an LCD.");
          return;
        #endif
      }
      else {
        g26_prime_flag++;
        g26_prime_length = parser.value_linear_units();
        if (!WITHIN(g26_prime_length, 0.0, 25.0)) {
          SERIAL_PROTOCOLLNPGM("?Specified prime length not plausible.");
          return;
        }
      }
    }

    if (parser.seenval('F')) {
      g26_filament_diameter = parser.value_linear_units();
      if (!WITHIN(g26_filament_diameter, 1.0, 4.0)) {
        SERIAL_PROTOCOLLNPGM("?Specified filament size not plausible.");
        return;
      }
    }
    g26_extrusion_multiplier *= sq(1.75) / sq(g26_filament_diameter);

    g26_extrusion_multiplier *= g26_filament_diameter * sq(g26_nozzle) / sq(0.3);

    if (parser.seenval('H')) {
      g26_hotend_temp = parser.value_celsius();
      if (!WITHIN(g26_hotend_temp, 165, 280)) {
        SERIAL_PROTOCOLLNPGM("?Specified nozzle temperature not plausible.");
        return;
      }
    }

    if (parser.seen('U')) {
      srand(millis());
      random_deviation = parser.has_value() ? parser.value_float() : 50.0;
    }

    int16_t g26_repeats;
    #if ENABLED(NEWPANEL)
      g26_repeats = parser.intval('R', GRID_MAX_POINTS + 1);
    #else
      if (!parser.seen('R')) {
        SERIAL_PROTOCOLLNPGM("?(R)epeat must be specified when not using an LCD.");
        return;
      }
      else
        g26_repeats = parser.has_value() ? parser.value_int() : GRID_MAX_POINTS + 1;
    #endif
    if (g26_repeats < 1) {
      SERIAL_PROTOCOLLNPGM("?(R)epeat value not plausible; must be at least 1.");
      return;
    }

    g26_x_pos = parser.seenval('X') ? RAW_X_POSITION(parser.value_linear_units()) : current_position[X_AXIS];
    g26_y_pos = parser.seenval('Y') ? RAW_Y_POSITION(parser.value_linear_units()) : current_position[Y_AXIS];
    if (!position_is_reachable(g26_x_pos, g26_y_pos)) {
      SERIAL_PROTOCOLLNPGM("?Specified X,Y coordinate out of bounds.");
      return;
    }

    set_bed_leveling_enabled(!parser.seen('D'));

    if (current_position[Z_AXIS] < Z_CLEARANCE_BETWEEN_PROBES) {
      do_blocking_move_to_z(Z_CLEARANCE_BETWEEN_PROBES);
      stepper.synchronize();
      set_current_from_destination();
    }

    if (turn_on_heaters() != G26_OK) goto LEAVE;

    current_position[E_AXIS] = 0.0;
    sync_plan_position_e();

    if (g26_prime_flag && prime_nozzle() != G26_OK) goto LEAVE;

    ZERO(circle_flags);
    ZERO(horizontal_mesh_line_flags);
    ZERO(vertical_mesh_line_flags);

    set_destination_from_current();
    destination[Z_AXIS] = g26_layer_height;
    move_to(destination, 0.0);
    move_to(destination, g26_ooze_amount);

    #if ENABLED(ULTRA_LCD)
      lcd_external_control = true;
    #endif

    float sin_table[360 / 30 + 1], cos_table[360 / 30 + 1];
    for (i = 0; i <= 360 / 30; i++) {
      cos_table[i] = SIZE_OF_INTERSECTION_CIRCLES * cos(RADIANS(valid_trig_angle(i * 30.0)));
      sin_table[i] = SIZE_OF_INTERSECTION_CIRCLES * sin(RADIANS(valid_trig_angle(i * 30.0)));
    }

    do {
      location = g26_continue_with_closest
        ? find_closest_circle_to_print(current_position[X_AXIS], current_position[Y_AXIS])
        : find_closest_circle_to_print(g26_x_pos, g26_y_pos);

      if (location.x_index >= 0 && location.y_index >= 0) {
        const float circle_x = _GET_MESH_X(location.x_index),
                    circle_y = _GET_MESH_Y(location.y_index);

        if (!position_is_reachable(circle_x, circle_y)) continue;

        xi = location.x_index;
        yi = location.y_index;

        if (g26_debug_flag) {
          SERIAL_ECHOPAIR("   Doing circle at: (xi=", xi);
          SERIAL_ECHOPAIR(", yi=", yi);
          SERIAL_CHAR(')');
          SERIAL_EOL();
        }

        start_angle = 0.0;
        end_angle   = 360.0;
        if (xi == 0) {
          start_angle = -90.0;
          end_angle   =  90.0;
          if (yi == 0)
            start_angle = 0.0;
          else if (yi == GRID_MAX_POINTS_Y - 1)
            end_angle = 0.0;
        }
        else if (xi == GRID_MAX_POINTS_X - 1) {
          start_angle =  90.0;
          end_angle   = 270.0;
          if (yi == 0)
            end_angle = 180.0;
          else if (yi == GRID_MAX_POINTS_Y - 1)
            start_angle = 180.0;
        }
        else if (yi == 0) {
          start_angle =   0.0;
          end_angle   = 180.0;
        }
        else if (yi == GRID_MAX_POINTS_Y - 1) {
          start_angle = 180.0;
          end_angle   = 360.0;
        }

        for (tmp = start_angle; tmp < end_angle - 0.1; tmp += 30.0) {

          #if ENABLED(NEWPANEL)
            if (user_canceled()) goto LEAVE;
          #endif

          int tmp_div_30 = tmp / 30.0;
          if (tmp_div_30 < 0) tmp_div_30 += 360 / 30;
          if (tmp_div_30 > 11) tmp_div_30 -= 360 / 30;

          float rx = circle_x + cos_table[tmp_div_30],
                ry = circle_y + sin_table[tmp_div_30],
                xe = circle_x + cos_table[tmp_div_30 + 1],
                ye = circle_y + sin_table[tmp_div_30 + 1];
          #if IS_KINEMATIC
            if (!position_is_reachable(rx, ry) || !position_is_reachable(xe, ye)) continue;
          #else
            rx = constrain(rx, X_MIN_POS + 1, X_MAX_POS - 1);
            ry = constrain(ry, Y_MIN_POS + 1, Y_MAX_POS - 1);
            xe = constrain(xe, X_MIN_POS + 1, X_MAX_POS - 1);
            ye = constrain(ye, Y_MIN_POS + 1, Y_MAX_POS - 1);
          #endif

          print_line_from_here_to_there(rx, ry, g26_layer_height, xe, ye, g26_layer_height);

        }
        if (look_for_lines_to_connect())
          goto LEAVE;
      }
    } while (--g26_repeats && location.x_index >= 0 && location.y_index >= 0);

    LEAVE:
    lcd_setstatusPGM(PSTR("Leaving G26"), -1);

    retract_filament(destination);
    destination[Z_AXIS] = Z_CLEARANCE_BETWEEN_PROBES;

    move_to(destination, 0);

    destination[X_AXIS] = g26_x_pos;
    destination[Y_AXIS] = g26_y_pos;

    move_to(destination, 0);

    #if ENABLED(ULTRA_LCD)
      lcd_external_control = false;
    #endif

    if (!g26_keep_heaters_on) {
      #if HAS_TEMP_BED
        thermalManager.setTargetBed(0);
      #endif
      thermalManager.setTargetHotend(0, 0);
    }
  }

#endif

/**
 * Marlin 3D Printer Firmware
 * Copyright (C) 2016 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (C) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 */
