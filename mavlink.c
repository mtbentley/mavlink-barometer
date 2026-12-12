/* Read-only, eponymous SQLite table for timestamp-prefixed MAVLink frames. */
#include <dialect.h>
#include <sqlite3ext.h>
#include <stdio.h>
SQLITE_EXTENSION_INIT1

typedef struct {
  sqlite3_vtab_cursor base;
  FILE *file;
  char *path;
  sqlite3_int64 record;
  uint64_t timestamp;
  uint8_t frame[280];
  const Message *message;
} Cursor;

static int connect_log(sqlite3 *db, void *aux, int argc,
                       const char *const *argv, sqlite3_vtab **out,
                       char **err) {
  (void)aux;
  (void)argc;
  (void)argv;
  (void)err;
  int rc = sqlite3_vtab_config(db, SQLITE_VTAB_DIRECTONLY);
  if (rc != SQLITE_OK)
    return rc;
  sqlite3_str *sql = sqlite3_str_new(db);
  sqlite3_str_appendall(
      sql, "CREATE TABLE x(path TEXT HIDDEN,timestamp_us INTEGER,system_id "
           "INTEGER,component_id INTEGER,packet_seq INTEGER,msg_id "
           "INTEGER,message TEXT");
  for (size_t i = 0; i < sizeof columns / sizeof columns[0]; ++i)
    sqlite3_str_appendf(sql, ",\"%w\"", columns[i]);
  sqlite3_str_appendall(sql, ")");
  char *schema = sqlite3_str_finish(sql);
  if (!schema)
    return SQLITE_NOMEM;
  rc = sqlite3_declare_vtab(db, schema);
  sqlite3_free(schema);
  if (rc != SQLITE_OK)
    return rc;
  *out = sqlite3_malloc(sizeof **out);
  if (!*out)
    return SQLITE_NOMEM;
  memset(*out, 0, sizeof **out);
  return SQLITE_OK;
}

static int disconnect_log(sqlite3_vtab *table) {
  sqlite3_free(table);
  return SQLITE_OK;
}

static int plan(sqlite3_vtab *table, sqlite3_index_info *info) {
  (void)table;
  for (int i = 0; i < info->nConstraint; ++i) {
    const struct sqlite3_index_constraint *term = &info->aConstraint[i];
    if (term->usable && term->iColumn == 0 &&
        term->op == SQLITE_INDEX_CONSTRAINT_EQ) {
      info->aConstraintUsage[i].argvIndex = 1;
      info->aConstraintUsage[i].omit = 1;
      return SQLITE_OK;
    }
  }
  return SQLITE_CONSTRAINT;
}

static int open_cursor(sqlite3_vtab *table, sqlite3_vtab_cursor **out) {
  (void)table;
  Cursor *c = sqlite3_malloc(sizeof *c);
  if (!c)
    return SQLITE_NOMEM;
  memset(c, 0, sizeof *c);
  *out = &c->base;
  return SQLITE_OK;
}

static void reset_cursor(Cursor *c) {
  if (c->file)
    fclose(c->file);
  sqlite3_free(c->path);
  c->file = NULL;
  c->path = NULL;
  c->record = 0;
  c->message = NULL;
}

static int close_cursor(sqlite3_vtab_cursor *base) {
  reset_cursor((Cursor *)base);
  sqlite3_free(base);
  return SQLITE_OK;
}

static int bad_record(Cursor *c) {
  int io = ferror(c->file);
  c->base.pVtab->zErrMsg = sqlite3_mprintf(
      "%s: %s at record %lld", c->path,
      io ? "read error" : "invalid or truncated tlog", c->record);
  return io ? SQLITE_IOERR_READ : SQLITE_CORRUPT_VTAB;
}

static int next_record(sqlite3_vtab_cursor *base) {
  Cursor *c = (Cursor *)base;
  uint8_t *p = c->frame;
  c->message = NULL;
  for (;;) {
    uint8_t stamp[8];
    size_t got = fread(stamp, 1, sizeof stamp, c->file);
    if (!got && feof(c->file) && !ferror(c->file))
      return SQLITE_OK;
    ++c->record;
    if (got != sizeof stamp || fread(p, 1, 3, c->file) != 3 ||
        (p[0] != 0xfd && p[0] != 0xfe))
      return bad_record(c);
    size_t header = m2_header(p);
    size_t n = header + p[1] + 2;
    if (p[0] == 0xfd && (p[2] & 1))
      n += 13;
    if (fread(p + 3, 1, n - 3, c->file) != n - 3)
      return bad_record(c);
    uint32_t id = m2_id(p);
    const Message *msg = lookup(id);
    if (!msg || !m2_valid(p, n, id, msg->extra))
      continue;
    c->message = msg;
    c->timestamp = 0;
    for (size_t i = 0; i < sizeof stamp; ++i)
      c->timestamp = (c->timestamp << 8) | stamp[i];
    /* Restore bytes trimmed by MAVLink 2, including omitted extensions. */
    memset(p + header + p[1], 0, 255 - p[1]);
    return SQLITE_OK;
  }
}

static int filter(sqlite3_vtab_cursor *base, int idx, const char *str, int argc,
                  sqlite3_value **argv) {
  (void)idx;
  (void)str;
  (void)argc;
  Cursor *c = (Cursor *)base;
  reset_cursor(c);
  if (sqlite3_value_type(argv[0]) == SQLITE_NULL)
    return SQLITE_OK;
  const char *path = (const char *)sqlite3_value_text(argv[0]);
  if (!path)
    return SQLITE_NOMEM;
  if (strlen(path) != (size_t)sqlite3_value_bytes(argv[0]))
    return SQLITE_MISMATCH;
  c->path = sqlite3_mprintf("%s", path);
  if (!c->path)
    return SQLITE_NOMEM;
  c->file = fopen(path, "rb");
  if (!c->file) {
    base->pVtab->zErrMsg = sqlite3_mprintf("cannot open tlog: %s", path);
    return SQLITE_CANTOPEN;
  }
  return next_record(base);
}

static int eof(sqlite3_vtab_cursor *base) { return !((Cursor *)base)->message; }
static int rowid(sqlite3_vtab_cursor *base, sqlite3_int64 *id) {
  *id = ((Cursor *)base)->record;
  return SQLITE_OK;
}

static void unsigned_result(sqlite3_context *ctx, uint64_t value) {
  if (value <= INT64_MAX)
    sqlite3_result_int64(ctx, (sqlite3_int64)value);
  else
    sqlite3_result_text(ctx, sqlite3_mprintf("%llu", (sqlite3_uint64)value), -1,
                        sqlite3_free);
}

static void field_result(sqlite3_context *ctx, const Field *f,
                         const uint8_t *data) {
  const uint8_t *p = data + f->offset;
  if (f->kind == M2_BLOB) {
    sqlite3_result_blob(ctx, p, f->size, SQLITE_TRANSIENT);
    return;
  }
  if (f->kind == M2_TEXT) {
    const uint8_t *end = memchr(p, 0, f->size);
    sqlite3_result_text(ctx, (const char *)p, end ? (int)(end - p) : f->size,
                        SQLITE_TRANSIENT);
    return;
  }
  union {
    int8_t i8;
    uint8_t u8;
    int16_t i16;
    uint16_t u16;
    int32_t i32;
    uint32_t u32;
    int64_t i64;
    uint64_t u64;
    float real;
    double dbl;
  } v;
  m2_copy(&v, p, f->size, f->size);
  switch (f->kind) {
  case M2_INT8:
    sqlite3_result_int(ctx, v.i8);
    break;
  case M2_UINT8:
    sqlite3_result_int(ctx, v.u8);
    break;
  case M2_INT16:
    sqlite3_result_int(ctx, v.i16);
    break;
  case M2_UINT16:
    sqlite3_result_int(ctx, v.u16);
    break;
  case M2_INT32:
    sqlite3_result_int64(ctx, v.i32);
    break;
  case M2_UINT32:
    sqlite3_result_int64(ctx, v.u32);
    break;
  case M2_INT64:
    sqlite3_result_int64(ctx, v.i64);
    break;
  case M2_UINT64:
    unsigned_result(ctx, v.u64);
    break;
  case M2_FLOAT:
    sqlite3_result_double(ctx, v.real);
    break;
  case M2_DOUBLE:
    sqlite3_result_double(ctx, v.dbl);
    break;
  default:
    break;
  }
}

static int column(sqlite3_vtab_cursor *base, sqlite3_context *ctx, int index) {
  Cursor *c = (Cursor *)base;
  const uint8_t *p = c->frame;
  size_t seq = p[0] == 0xfd ? 4 : 2;
  switch (index) {
  case 0:
    sqlite3_result_text(ctx, c->path, -1, SQLITE_TRANSIENT);
    break;
  case 1:
    unsigned_result(ctx, c->timestamp);
    break;
  case 2:
    sqlite3_result_int(ctx, p[seq + 1]);
    break;
  case 3:
    sqlite3_result_int(ctx, p[seq + 2]);
    break;
  case 4:
    sqlite3_result_int(ctx, p[seq]);
    break;
  case 5:
    sqlite3_result_int(ctx, m2_id(p));
    break;
  case 6:
    sqlite3_result_text(ctx, c->message->name, -1, SQLITE_STATIC);
    break;
  default:
    for (int i = 0; i < c->message->count; ++i) {
      const Field *f = &c->message->fields[i];
      if (f->column == index) {
        field_result(ctx, f, p + m2_header(p));
        return SQLITE_OK;
      }
    }
    sqlite3_result_null(ctx);
  }
  return SQLITE_OK;
}

static const sqlite3_module module = {.iVersion = 1,
                                      .xConnect = connect_log,
                                      .xBestIndex = plan,
                                      .xDisconnect = disconnect_log,
                                      .xOpen = open_cursor,
                                      .xClose = close_cursor,
                                      .xFilter = filter,
                                      .xNext = next_record,
                                      .xEof = eof,
                                      .xColumn = column,
                                      .xRowid = rowid};

int sqlite3_mavlink_init(sqlite3 *db, char **error,
                         const sqlite3_api_routines *api) {
  SQLITE_EXTENSION_INIT2(api);
  if (sqlite3_libversion_number() < 3031000) {
    *error = sqlite3_mprintf("SQLite 3.31+ required");
    return SQLITE_ERROR;
  }
  return sqlite3_create_module(db, "mavlink", &module, NULL);
}
