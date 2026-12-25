#ifndef CONFIGURATION_STORE_H
#define CONFIGURATION_STORE_H

#include "MarlinConfig.h"
#include "at24cxx.h"

#define E2END			2048

class MarlinSettings {
  public:
    MarlinSettings() { }

    static void reset();
    static bool save();

    #if ENABLED(EEPROM_SETTINGS)
      static bool load();

      #if ENABLED(AUTO_BED_LEVELING_UBL)
        FORCE_INLINE static int16_t get_start_of_meshes() { return meshes_begin; }
        FORCE_INLINE static int16_t get_end_of_meshes() { return meshes_end; }
        static uint16_t calc_num_meshes();
        static void store_mesh(const int8_t slot);
        static void load_mesh(const int8_t slot, void * const into=NULL);

      #endif
    #else
      FORCE_INLINE
      static bool load() { reset(); report(); return true; }
    #endif

    #if DISABLED(DISABLE_M503)
      static void report(const bool forReplay=false);
    #else
      FORCE_INLINE
      static void report(const bool forReplay=false) { UNUSED(forReplay); }
    #endif

  private:
    static void postprocess();

    #if ENABLED(EEPROM_SETTINGS)
      static bool eeprom_error;

      #if ENABLED(AUTO_BED_LEVELING_UBL)
        static int16_t meshes_begin;
        const static int16_t meshes_end = E2END - 128;

      #endif

      static void write_data(int &pos, const uint8_t *value, uint16_t size, uint16_t *crc);
      static void read_data(int &pos, uint8_t *value, uint16_t size, uint16_t *crc);
    #endif
};

extern MarlinSettings settings;

#endif
