#include "storage.h"
#include <flashdb.h>
#include <string.h>

static struct fdb_kvdb db;

bool storage_init(void)
{
  return fdb_kvdb_init(&db, "servo", "settings", NULL, NULL) == FDB_NO_ERR;
}

static bool valid_request(const char *key, const void *data, size_t size)
{
  return db.parent.init_ok && key && *key && strlen(key) < FDB_KV_NAME_MAX &&
         data && size > 0 && size < db.parent.sec_size;
}

bool storage_read(const char *key, void *data, size_t size)
{
  struct fdb_kv kv;
  struct fdb_blob blob;
  if (!valid_request(key, data, size) || !fdb_kv_get_obj(&db, key, &kv) || kv.value_len != size)
    return false;

  fdb_blob_make(&blob, data, size);
  fdb_kv_to_blob(&kv, &blob);
  return fdb_blob_read(&db.parent, &blob) == size;
}

bool storage_write(const char *key, const void *data, size_t size)
{
  struct fdb_blob blob;
  if (!valid_request(key, data, size))
    return false;

  return fdb_kv_set_blob(&db, key, fdb_blob_make(&blob, data, size)) == FDB_NO_ERR;
}
