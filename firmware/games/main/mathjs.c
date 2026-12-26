// Math Music's own small JavaScript. See mathjs.h.
//
// How it works:
//   1. reading: the text becomes a tree of nodes (node_t). Names are looked up when a function has been read:
//      its own variables, the variables of the functions around it, the global ones, or Math (sin, PI...).
//      Lists of plain numbers / texts ([1, 2, [3, 4]]) become finished values right away: a MIDI song is mostly that.
//   2. playing: ev() works out a node, exec() runs a statement. A mistake jumps back (longjmp) to mj_sample(),
//      which gives NaN (the Studio gives 0 then too) and remembers the reason.
//   3. memory: what the code makes once (at the start) stays. What it makes while working out ONE sample
//      (like [1, 2, 3][t >> 12 & 3]) goes in a scratch area that is emptied after every sample; when such a thing is
//      kept in a global variable, a lasting copy is made first.
//   4. a song that Bytebeat Studio made from a MIDI file is recognised (the same code, spaces don't matter) and
//      played by C code: the Studio's code looks at every note at every sample, much too slow for the device.
#include "mathjs.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <setjmp.h>
#include <stdarg.h>
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#include "esp_timer.h"
#define BIG_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#define BIG_REALLOC(p, n) heap_caps_realloc((p), (n), MALLOC_CAP_SPIRAM)
static int64_t now_us(void) { return esp_timer_get_time(); }
#else
#include <time.h>
#define BIG_ALLOC(n) malloc(n)
#define BIG_REALLOC(p, n) realloc((p), (n))
static int64_t now_us(void) { return (int64_t)clock() * 1000000 / CLOCKS_PER_SEC; }
#endif
#define BIG_FREE(p) free(p)

#define PERM_CAP (16u << 20)        // memory for one song (the board has 32 MB)
#define CHUNK (1u << 20)
#define SCR_SIZE (256u << 10)       // scratch memory for one sample
#define VS_N 16384                  // variables of running functions
#define MAX_NEST 100                // ( [ { inside each other while reading (the reader calls itself)
#define MAX_EDEPTH 4000             // nodes inside nodes while working out
#define STACK_BUDGET (112 * 1024)   // stack the math may use (the helper task has 160 KB; the rest is for C functions)
#define SAMPLE_STEPS 3000000        // loop rounds + calls in one sample
#define INIT_STEPS 300000000LL      // ... in the start part of a funcbeat

volatile double mj_x = 128, mj_y = 128;

// ------------------------------------------------------------------ values

enum { T_UND, T_NUM, T_STR, T_ARR, T_OBJ, T_FUN, T_NAT };
typedef struct fn fn_t;
typedef struct val val_t;
typedef struct { uint32_t len; uint8_t wide; void *d; } str_t;
typedef struct { uint32_t len, cap; uint8_t ty; val_t *v; } arr_t;      // ty: a typed array (Uint8Array...)
typedef struct { uint32_t n, cap; int32_t *k; val_t *v; } obj_t;
struct val { uint8_t t; int32_t id; union { double n; str_t *s; arr_t *a; obj_t *o; fn_t *f; }; };

struct fn {
    int16_t np, nl;              // parameters, all local variables (the parameters first)
    int32_t body;
    uint8_t expr;                // the body is one expression (x => x * 2)
    fn_t *parent;
    val_t *frame;                // the variables of the newest running call (NULL = not running)
    int32_t s0, s1;              // where it is in the text
    int32_t *loc; int loccap;    // the names of the locals
    int32_t *pend; int npend, pendcap;   // names to look up when the function is read
    int32_t *hs; fn_t **hf; int nh, hcap; // function declarations: they exist from the start (hoisting)
    int32_t idx;
};

enum {
    N_NUM, N_CONST, N_UND, N_ID, N_GLOB, N_LOC, N_UP, N_NAT, N_JX, N_JY, N_UNK, N_FUNC,
    N_NEG, N_POS, N_NOT, N_BNOT, N_VOID, N_TYPEOF,
    N_BIN, N_LAND, N_LOR, N_NULLISH, N_COND, N_SEQ, N_ASSIGN, N_INC,
    N_MEMBER, N_INDEX, N_CALL, N_ARRAY, N_OBJECT, N_PROP,
    N_BLOCK, N_EXPR, N_IF, N_FOR, N_FOROF, N_WHILE, N_DO, N_BREAK, N_CONT, N_RET, N_EMPTY,
};
enum { O_ADD = 1, O_SUB, O_MUL, O_DIV, O_MOD, O_POW, O_SHL, O_SHR, O_USHR, O_AND, O_OR, O_XOR,
       O_LT, O_GT, O_LE, O_GE, O_EQ, O_NE, O_SEQ, O_SNE };

typedef struct { uint8_t op, k; uint16_t pad; int32_t a, b, c, nx; union { double n; void *p; int32_t i; } u; } node_t;

typedef struct chunk { struct chunk *next; uint32_t used, size, pad; } chunk_t;

enum { K_EOF, K_NUM, K_STR, K_NAME, K_P };

// method names: their atoms are made first, in this order
enum { A_LENGTH, A_CHARCODEAT, A_CHARAT, A_PUSH, A_POP, A_FILL, A_MAP, A_FOREACH, A_REDUCE, A_INDEXOF, A_SLICE,
       A_JOIN, A_INCLUDES, A_SOME, A_EVERY, A_FILTER, A_KNOWN };
static const char *const KNOWN_ATOMS[A_KNOWN] = {"length", "charCodeAt", "charAt", "push", "pop", "fill", "map", "forEach",
    "reduce", "indexOf", "slice", "join", "includes", "some", "every", "filter"};

typedef struct { double s, e, f, vel; int16_t w; } mnote_t;
typedef struct { double s, vel; int16_t k; } mdrum_t;
#define MAXACT 384
typedef struct midi {
    mnote_t *n; int nn, next, nact; int32_t act[MAXACT];
    mdrum_t *d; int nd, dnext, ndact; int32_t dact[MAXACT];
    val_t wf[16]; int8_t wnat[16]; int nw;
    val_t df[64]; int8_t dnat[64]; int ndf;
    double last;
} midi_t;

struct mj {
    node_t *N; int nn, ncap;
    char **an; int na, acap; int32_t *ahead, *anext;
    chunk_t *perm; size_t perm_total;
    uint8_t *scr; uint32_t scr_used; bool in_sample;
    fn_t *main; fn_t **fns; int nfns, fncap;
    val_t *glob;
    val_t *vs; int sp; val_t *fp; int edepth, cdepth;
    jmp_buf jb; char err[100]; char rterr[100];
    uintptr_t stack_low;         // below this the stack is too full: a mistake instead of a crash
    int64_t steps;
    val_t ret, fnv;
    int mode, rate, t_slot;
    bool uses_xy;
    const char *src, *end, *p, *prev_end;
    struct { uint8_t k; const char *s, *e; double n; } tk;
    fn_t *cur; int nest;
    uint32_t biggest;
    char info[80];
    midi_t *midi;
    double length;
};

static mj_t *M;     // the one being read / played right now

static const val_t UNDV = {.t = T_UND};
static inline val_t NUMV(double n) { val_t v; v.t = T_NUM; v.id = 0; v.n = n; return v; }

#define ERR(...) do { snprintf(M->err, sizeof(M->err), __VA_ARGS__); longjmp(M->jb, 1); } while (0)

// ------------------------------------------------------------------ memory

// the real check for "too deep": where the stack is now (counting calls can't know how big each step is)
static inline void stack_check(void)
{
    char probe;
    if ((uintptr_t)&probe < M->stack_low) ERR("Too deep: too many things inside each other");
}
#define NOINLINE __attribute__((noinline))

static void *palloc(size_t n)
{
    n = (n + 7) & ~(size_t)7;
    chunk_t *c = M->perm;
    if (n > CHUNK / 4)
    {
        // a big piece gets its own block (behind the current one, which keeps filling up)
        if (M->perm_total + n > PERM_CAP) ERR("Too big: not enough memory");
        chunk_t *b = BIG_ALLOC(sizeof(chunk_t) + n);
        if (!b) ERR("Not enough memory");
        b->used = b->size = n;
        M->perm_total += n;
        if (c) { b->next = c->next; c->next = b; }
        else { b->next = NULL; M->perm = b; b->used = b->size; }
        return b + 1;
    }
    if (!c || c->used + n > c->size)
    {
        if (M->perm_total + CHUNK > PERM_CAP) ERR("Too big: not enough memory");
        c = BIG_ALLOC(sizeof(chunk_t) + CHUNK);
        if (!c) ERR("Not enough memory");
        c->next = M->perm; c->used = 0; c->size = CHUNK;
        M->perm = c;
        M->perm_total += CHUNK;
    }
    void *r = (uint8_t *)(c + 1) + c->used;
    c->used += n;
    return r;
}
static void *salloc(size_t n)
{
    n = (n + 7) & ~(size_t)7;
    if (M->scr_used + n > SCR_SIZE) ERR("Too much memory in one sample");
    void *r = M->scr + M->scr_used;
    M->scr_used += n;
    return r;
}
static inline bool in_scr(const void *p) { return (const uint8_t *)p >= M->scr && (const uint8_t *)p < M->scr + SCR_SIZE; }
static void *alloc(size_t n) { return M->in_sample ? salloc(n) : palloc(n); }
static void *alloc_near(const void *owner, size_t n) { return in_scr(owner) ? salloc(n) : palloc(n); }

// a growing list (only while reading)
static void grow(void **p, int *cap, int need, size_t item)
{
    if (need <= *cap) return;
    int nc = *cap ? *cap * 2 : 16;
    while (nc < need) nc *= 2;
    void *q = BIG_REALLOC(*p, (size_t)nc * item);
    if (!q) ERR("Not enough memory");
    *p = q;
    *cap = nc;
}

// ------------------------------------------------------------------ names (atoms)

static uint32_t hash(const char *s, int n)
{
    uint32_t h = 2166136261u;
    for (int i = 0; i < n; i++) h = (h ^ (uint8_t)s[i]) * 16777619u;
    return h;
}
#define AHASH 2048
static int atom_find_n(const char *s, int n)
{
    uint32_t h = hash(s, n) % AHASH;
    for (int i = M->ahead[h]; i >= 0; i = M->anext[i])
        if ((int)strlen(M->an[i]) == n && !memcmp(M->an[i], s, n)) return i;
    return -1;
}
static int atom_n(const char *s, int n)
{
    int i = atom_find_n(s, n);
    if (i >= 0) return i;
    grow((void **)&M->an, &M->acap, M->na + 1, sizeof(char *));
    int cap2 = M->acap;
    if (cap2 > 0)
    {
        int32_t *nx = BIG_REALLOC(M->anext, (size_t)cap2 * sizeof(int32_t));
        if (!nx) ERR("Not enough memory");
        M->anext = nx;
    }
    bool was = M->in_sample;
    M->in_sample = false;            // names last
    char *c = palloc(n + 1);
    M->in_sample = was;
    memcpy(c, s, n);
    c[n] = 0;
    uint32_t h = hash(s, n) % AHASH;
    M->an[M->na] = c;
    M->anext[M->na] = M->ahead[h];
    M->ahead[h] = M->na;
    return M->na++;
}
static int atom(const char *s) { return atom_n(s, strlen(s)); }

// ------------------------------------------------------------------ numbers and texts like JavaScript

static inline int32_t to_i32(double d)
{
    if (d > -2147483648.0 && d < 2147483648.0) return (int32_t)d;
    if (!isfinite(d)) return 0;
    double m = fmod(trunc(d), 4294967296.0);
    if (m < 0) m += 4294967296.0;
    return (int32_t)(uint32_t)m;
}

static int num_to_c(double n, char *b, int size)
{
    if (isnan(n)) return snprintf(b, size, "NaN");
    if (isinf(n)) return snprintf(b, size, n < 0 ? "-Infinity" : "Infinity");
    if (n == 0) return snprintf(b, size, "0");
    if (n == floor(n) && fabs(n) < 1e21) return snprintf(b, size, "%.0f", n);
    for (int p = 1; p <= 17; p++)
    {
        snprintf(b, size, "%.*g", p, n);
        if (strtod(b, NULL) == n) break;
    }
    return strlen(b);
}

static inline uint32_t sch(const str_t *s, uint32_t i) { return s->wide ? ((uint16_t *)s->d)[i] : ((uint8_t *)s->d)[i]; }

static str_t *new_str(uint32_t len, bool wide)
{
    str_t *s = alloc(sizeof(str_t));
    s->len = len;
    s->wide = wide;
    s->d = alloc((size_t)len * (wide ? 2 : 1) + 1);
    return s;
}
static val_t str_val(str_t *s) { val_t v; v.t = T_STR; v.id = 0; v.s = s; return v; }
static val_t str_c(const char *c)
{
    uint32_t n = strlen(c);
    str_t *s = new_str(n, false);
    memcpy(s->d, c, n);
    return str_val(s);
}
// a text as a C string (for names and numbers): only short ones
static int str_to_c(const str_t *s, char *b, int size)
{
    int n = 0;
    for (uint32_t i = 0; i < s->len && n < size - 1; i++)
    {
        uint32_t c = sch(s, i);
        b[n++] = c < 256 ? (char)c : '?';
    }
    b[n] = 0;
    return n;
}

static double tonum(val_t v);
static val_t tostr(val_t v);

static NOINLINE double tonum_slow(val_t v)
{
    switch (v.t)
    {
    case T_UND: return NAN;
    case T_STR:
    {
        char b[80];
        if (v.s->len >= sizeof(b)) return NAN;
        str_to_c(v.s, b, sizeof(b));
        char *p = b;
        while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
        if (!*p) return 0;
        char *e;
        double d;
        if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) d = (double)strtoull(p + 2, &e, 16);
        else if (!strncmp(p, "Infinity", 8)) { d = INFINITY; e = p + 8; }
        else if (!strncmp(p, "-Infinity", 9)) { d = -INFINITY; e = p + 9; }
        else d = strtod(p, &e);
        if (e == p) return NAN;
        while (*e == ' ' || *e == '\t' || *e == '\n' || *e == '\r') e++;
        return *e ? NAN : d;
    }
    case T_ARR: return v.a->len == 0 ? 0 : v.a->len == 1 ? tonum(v.a->v[0]) : NAN;
    default: return NAN;
    }
}
static inline double tonum(val_t v) { return v.t == T_NUM ? v.n : tonum_slow(v); }

static inline bool truthy(val_t v)
{
    switch (v.t)
    {
    case T_NUM: return v.n != 0 && !isnan(v.n);
    case T_UND: return false;
    case T_STR: return v.s->len > 0;
    default: return true;
    }
}

static NOINLINE val_t concat(val_t a, val_t b)   // both texts
{
    str_t *x = a.s, *y = b.s;
    bool wide = x->wide || y->wide;
    if ((uint64_t)x->len + y->len > 8u << 20) ERR("Text too long");
    str_t *s = new_str(x->len + y->len, wide);
    for (uint32_t i = 0; i < x->len; i++) { uint32_t c = sch(x, i); if (wide) ((uint16_t *)s->d)[i] = c; else ((uint8_t *)s->d)[i] = c; }
    for (uint32_t i = 0; i < y->len; i++) { uint32_t c = sch(y, i); if (wide) ((uint16_t *)s->d)[x->len + i] = c; else ((uint8_t *)s->d)[x->len + i] = c; }
    return str_val(s);
}

static NOINLINE val_t tostr(val_t v)
{
    char b[40];
    switch (v.t)
    {
    case T_STR: return v;
    case T_NUM: num_to_c(v.n, b, sizeof(b)); return str_c(b);
    case T_UND: return str_c("undefined");
    case T_ARR:
    {
        val_t r = str_c("");
        for (uint32_t i = 0; i < v.a->len; i++)
        {
            if (i) r = concat(r, str_c(","));
            if (v.a->v[i].t != T_UND) r = concat(r, tostr(v.a->v[i]));
        }
        return r;
    }
    case T_OBJ: return str_c("[object Object]");
    default: return str_c("function");
    }
}

static bool str_eq(const str_t *a, const str_t *b)
{
    if (a->len != b->len) return false;
    for (uint32_t i = 0; i < a->len; i++) if (sch(a, i) != sch(b, i)) return false;
    return true;
}
static int str_cmp(const str_t *a, const str_t *b)
{
    for (uint32_t i = 0; i < a->len && i < b->len; i++)
    {
        uint32_t x = sch(a, i), y = sch(b, i);
        if (x != y) return x < y ? -1 : 1;
    }
    return a->len < b->len ? -1 : a->len > b->len;
}
static bool strict_eq(val_t a, val_t b)
{
    if (a.t != b.t) return false;
    switch (a.t)
    {
    case T_NUM: return a.n == b.n;
    case T_STR: return str_eq(a.s, b.s);
    case T_UND: return true;
    case T_NAT: return a.id == b.id;
    default: return a.a == b.a;
    }
}
static bool loose_eq(val_t a, val_t b)
{
    if (a.t == b.t) return strict_eq(a, b);
    if (a.t == T_UND || b.t == T_UND) return false;
    return tonum(a) == tonum(b);
}

static inline double numop(int op, double x, double y)
{
    switch (op)
    {
    case O_ADD: return x + y;
    case O_SUB: return x - y;
    case O_MUL: return x * y;
    case O_DIV: return x / y;
    case O_MOD: return fmod(x, y);
    case O_POW: return pow(x, y);
    case O_SHL: return (int32_t)((uint32_t)to_i32(x) << (to_i32(y) & 31));
    case O_SHR: return to_i32(x) >> (to_i32(y) & 31);
    case O_USHR: return (double)((uint32_t)to_i32(x) >> (to_i32(y) & 31));
    case O_AND: return to_i32(x) & to_i32(y);
    case O_OR: return to_i32(x) | to_i32(y);
    case O_XOR: return to_i32(x) ^ to_i32(y);
    case O_LT: return x < y;
    case O_GT: return x > y;
    case O_LE: return x <= y;
    case O_GE: return x >= y;
    case O_EQ: case O_SEQ: return x == y;
    case O_NE: case O_SNE: return x != y;
    }
    return NAN;
}

static NOINLINE val_t binop(int op, val_t a, val_t b)
{
    if (a.t == T_NUM && b.t == T_NUM) return NUMV(numop(op, a.n, b.n));
    switch (op)
    {
    case O_ADD:
        if (a.t == T_STR || b.t == T_STR || a.t == T_ARR || b.t == T_ARR || a.t == T_OBJ || b.t == T_OBJ)
            return concat(tostr(a), tostr(b));
        break;
    case O_EQ: return NUMV(loose_eq(a, b));
    case O_NE: return NUMV(!loose_eq(a, b));
    case O_SEQ: return NUMV(strict_eq(a, b));
    case O_SNE: return NUMV(!strict_eq(a, b));
    case O_LT: case O_GT: case O_LE: case O_GE:
        if (a.t == T_STR && b.t == T_STR)
        {
            int c = str_cmp(a.s, b.s);
            return NUMV(op == O_LT ? c < 0 : op == O_GT ? c > 0 : op == O_LE ? c <= 0 : c >= 0);
        }
        break;
    }
    return NUMV(numop(op, tonum(a), tonum(b)));
}

// ------------------------------------------------------------------ arrays and objects

static val_t typed(const arr_t *a, val_t v)
{
    if (!a->ty) return v;
    double d = tonum(v);
    switch (a->ty)
    {
    case 1: return NUMV((int8_t)to_i32(d));
    case 2: return NUMV((uint8_t)to_i32(d));
    case 3: return NUMV((int16_t)to_i32(d));
    case 4: return NUMV((uint16_t)to_i32(d));
    case 5: return NUMV(to_i32(d));
    case 6: return NUMV((uint32_t)to_i32(d));
    case 7: return NUMV((float)d);
    default: return NUMV(d);
    }
}

static arr_t *new_arr(uint32_t n, val_t fillv)
{
    if (n > (4u << 20)) ERR("List too long");
    arr_t *a = alloc(sizeof(arr_t));
    a->len = a->cap = n;
    a->ty = 0;
    a->v = alloc((size_t)(n ? n : 1) * sizeof(val_t));
    for (uint32_t i = 0; i < n; i++) a->v[i] = fillv;
    return a;
}
static val_t arr_val(arr_t *a) { val_t v; v.t = T_ARR; v.id = 0; v.a = a; return v; }

static val_t promote(val_t v, int depth);
// a value that goes into something that lasts: the scratch things in it need a lasting copy
static inline val_t keep(const void *owner, val_t v)
{
    if (!M->in_sample || in_scr(owner)) return v;
    if ((v.t == T_STR || v.t == T_ARR || v.t == T_OBJ) && in_scr(v.a)) return promote(v, 0);
    return v;
}
static NOINLINE val_t promote(val_t v, int depth)
{
    if (depth > 40) ERR("Too deep");
    if (v.t == T_STR && in_scr(v.s))
    {
        str_t *s = palloc(sizeof(str_t));
        *s = *v.s;
        size_t n = (size_t)s->len * (s->wide ? 2 : 1) + 1;
        s->d = palloc(n);
        memcpy(s->d, v.s->d, n);
        v.s = s;
    }
    else if (v.t == T_ARR && in_scr(v.a))
    {
        arr_t *a = palloc(sizeof(arr_t));
        *a = *v.a;
        a->cap = a->len;
        a->v = palloc((size_t)(a->len ? a->len : 1) * sizeof(val_t));
        for (uint32_t i = 0; i < a->len; i++) a->v[i] = promote(v.a->v[i], depth + 1);
        v.a = a;
    }
    else if (v.t == T_OBJ && in_scr(v.o))
    {
        obj_t *o = palloc(sizeof(obj_t));
        *o = *v.o;
        o->cap = o->n ? o->n : 1;
        o->k = palloc(o->cap * sizeof(int32_t));
        o->v = palloc(o->cap * sizeof(val_t));
        for (uint32_t i = 0; i < o->n; i++) { o->k[i] = v.o->k[i]; o->v[i] = promote(v.o->v[i], depth + 1); }
        v.o = o;
    }
    return v;
}

static void arr_resize(arr_t *a, uint32_t n)
{
    if (n > (4u << 20)) ERR("List too long");
    if (n > a->cap)
    {
        uint32_t nc = a->cap * 2 > n ? a->cap * 2 : n;
        if (nc < 4) nc = 4;
        val_t *nv = alloc_near(a, (size_t)nc * sizeof(val_t));
        memcpy(nv, a->v, (size_t)a->len * sizeof(val_t));
        a->v = nv;
        a->cap = nc;
    }
    for (uint32_t i = a->len; i < n; i++) a->v[i] = a->ty ? NUMV(0) : UNDV;
    a->len = n;
}

static obj_t *new_obj(void)
{
    obj_t *o = alloc(sizeof(obj_t));
    o->n = 0;
    o->cap = 4;
    o->k = alloc(4 * sizeof(int32_t));
    o->v = alloc(4 * sizeof(val_t));
    return o;
}
static val_t obj_val(obj_t *o) { val_t v; v.t = T_OBJ; v.id = 0; v.o = o; return v; }
static int obj_find(const obj_t *o, int at)
{
    for (uint32_t i = 0; i < o->n; i++) if (o->k[i] == at) return i;
    return -1;
}
static void obj_set(obj_t *o, int at, val_t v)
{
    int i = obj_find(o, at);
    if (i >= 0) { o->v[i] = keep(o, v); return; }
    if (o->n == o->cap)
    {
        uint32_t nc = o->cap * 2;
        int32_t *nk = alloc_near(o, nc * sizeof(int32_t));
        val_t *nv = alloc_near(o, nc * sizeof(val_t));
        memcpy(nk, o->k, o->n * sizeof(int32_t));
        memcpy(nv, o->v, o->n * sizeof(val_t));
        o->k = nk; o->v = nv; o->cap = nc;
    }
    o->k[o->n] = at;
    o->v[o->n++] = keep(o, v);
}

// the name of a key ([36] and ["36"] are the same)
static int key_atom(val_t k, bool make)
{
    char b[64];
    if (k.t == T_NUM) num_to_c(k.n, b, sizeof(b));
    else if (k.t == T_STR) { if (k.s->len >= sizeof(b)) return -1; str_to_c(k.s, b, sizeof(b)); }
    else if (k.t == T_UND) strcpy(b, "undefined");
    else return -1;
    return make ? atom(b) : atom_find_n(b, strlen(b));
}

static val_t get_prop(val_t o, int at)
{
    if (at == A_LENGTH)
    {
        if (o.t == T_ARR) return NUMV(o.a->len);
        if (o.t == T_STR) return NUMV(o.s->len);
    }
    if (o.t == T_OBJ) { int i = obj_find(o.o, at); return i >= 0 ? o.o->v[i] : UNDV; }
    if (o.t == T_UND) ERR("Can't read .%s of undefined", M->an[at]);
    return UNDV;
}
static NOINLINE val_t get_index(val_t o, val_t key)
{
    if (key.t == T_NUM)
    {
        double d = key.n;
        if (o.t == T_ARR) return d >= 0 && d < o.a->len && d == (uint32_t)d ? o.a->v[(uint32_t)d] : UNDV;
        if (o.t == T_STR)
        {
            if (!(d >= 0 && d < o.s->len && d == (uint32_t)d)) return UNDV;
            uint32_t c = sch(o.s, (uint32_t)d);
            str_t *s = new_str(1, c > 255);
            if (c > 255) ((uint16_t *)s->d)[0] = c; else ((uint8_t *)s->d)[0] = c;
            return str_val(s);
        }
    }
    if (o.t == T_UND) ERR("Can't read [ ] of undefined");
    if (o.t == T_OBJ || o.t == T_ARR || o.t == T_STR)
    {
        int at = key_atom(key, false);
        return at >= 0 ? get_prop(o, at) : UNDV;
    }
    return UNDV;
}
static NOINLINE void set_prop(val_t o, int at, val_t v)
{
    if (o.t == T_OBJ) { obj_set(o.o, at, v); return; }
    if (o.t == T_ARR && at == A_LENGTH) { double n = tonum(v); if (n >= 0 && n == floor(n)) { if ((uint32_t)n < o.a->len) o.a->len = (uint32_t)n; else arr_resize(o.a, (uint32_t)n); } return; }
    if (o.t == T_UND) ERR("Can't set .%s of undefined", M->an[at]);
}
static NOINLINE void set_index(val_t o, val_t key, val_t v)
{
    if (o.t == T_ARR && key.t == T_NUM)
    {
        double d = key.n;
        if (d >= 0 && d == floor(d) && d < (4u << 20))
        {
            uint32_t i = (uint32_t)d;
            if (i >= o.a->len) arr_resize(o.a, i + 1);
            o.a->v[i] = keep(o.a, typed(o.a, v));
        }
        return;
    }
    if (o.t == T_OBJ) { int at = key_atom(key, true); if (at >= 0) obj_set(o.o, at, v); return; }
    if (o.t == T_UND) ERR("Can't set [ ] of undefined");
}

// ------------------------------------------------------------------ built-in functions (Math and a few more)

enum { F_ABS, F_ACOS, F_ACOSH, F_ASIN, F_ASINH, F_ATAN, F_ATANH, F_CBRT, F_CEIL, F_COS, F_COSH, F_EXP, F_EXPM1, F_FLOOR,
       F_FROUND, F_LOG, F_LOG1P, F_LOG10, F_LOG2, F_ROUND, F_SIGN, F_SIN, F_SINH, F_SQRT, F_TAN, F_TANH, F_TRUNC, F_INT,
       F_CLZ32, F_ATAN2, F_POW, F_IMUL, F_MAX, F_MIN, F_HYPOT, F_RANDOM,
       F_ARRAY, F_I8, F_U8, F_I16, F_U16, F_I32, F_U32, F_F32, F_F64, F_NUMBER, F_STRING, F_PARSEINT, F_PARSEFLOAT,
       F_ISNAN, F_ISFINITE, F_FROMCHARCODE, F_COUNT };
static const char *const F_NAMES[F_COUNT] = {"abs", "acos", "acosh", "asin", "asinh", "atan", "atanh", "cbrt", "ceil",
    "cos", "cosh", "exp", "expm1", "floor", "fround", "log", "log1p", "log10", "log2", "round", "sign", "sin", "sinh",
    "sqrt", "tan", "tanh", "trunc", "int", "clz32", "atan2", "pow", "imul", "max", "min", "hypot", "random",
    "Array", "Int8Array", "Uint8Array", "Int16Array", "Uint16Array", "Int32Array", "Uint32Array", "Float32Array",
    "Float64Array", "Number", "String", "parseInt", "parseFloat", "isNaN", "isFinite", "fromCharCode"};
#define F_MATH_LAST F_RANDOM      // Math.xxx = these (the others are not in Math)
static const struct { const char *name; double v; } CONSTS[] = {
    {"PI", M_PI}, {"E", M_E}, {"LN2", M_LN2}, {"LN10", M_LN10}, {"LOG2E", M_LOG2E}, {"LOG10E", M_LOG10E},
    {"SQRT2", M_SQRT2}, {"SQRT1_2", M_SQRT1_2},
};

static uint32_t rng = 2463534242u;
static inline double rnd01(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng / 4294967296.0; }

static val_t call_val(val_t f, val_t *args, int argc);

static NOINLINE val_t native(int id, val_t *a, int n)
{
    double x = n > 0 ? tonum(a[0]) : NAN;
    switch (id)
    {
    case F_ABS: return NUMV(fabs(x));
    case F_ACOS: return NUMV(acos(x));
    case F_ACOSH: return NUMV(acosh(x));
    case F_ASIN: return NUMV(asin(x));
    case F_ASINH: return NUMV(asinh(x));
    case F_ATAN: return NUMV(atan(x));
    case F_ATANH: return NUMV(atanh(x));
    case F_CBRT: return NUMV(cbrt(x));
    case F_CEIL: return NUMV(ceil(x));
    case F_COS: return NUMV(cos(x));
    case F_COSH: return NUMV(cosh(x));
    case F_EXP: return NUMV(exp(x));
    case F_EXPM1: return NUMV(expm1(x));
    case F_FLOOR: case F_INT: return NUMV(floor(x));
    case F_FROUND: return NUMV((float)x);
    case F_LOG: return NUMV(log(x));
    case F_LOG1P: return NUMV(log1p(x));
    case F_LOG10: return NUMV(log10(x));
    case F_LOG2: return NUMV(log2(x));
    case F_ROUND: return NUMV(floor(x + 0.5));
    case F_SIGN: return NUMV(isnan(x) ? x : x > 0 ? 1 : x < 0 ? -1 : x);
    case F_SIN: return NUMV(sin(x));
    case F_SINH: return NUMV(sinh(x));
    case F_SQRT: return NUMV(sqrt(x));
    case F_TAN: return NUMV(tan(x));
    case F_TANH: return NUMV(tanh(x));
    case F_TRUNC: return NUMV(trunc(x));
    case F_CLZ32: { uint32_t u = (uint32_t)to_i32(x); return NUMV(u ? __builtin_clz(u) : 32); }
    case F_ATAN2: return NUMV(atan2(x, n > 1 ? tonum(a[1]) : NAN));
    case F_POW: return NUMV(pow(x, n > 1 ? tonum(a[1]) : NAN));
    case F_IMUL: return NUMV((int32_t)((uint32_t)to_i32(x) * (uint32_t)to_i32(n > 1 ? tonum(a[1]) : 0)));
    case F_MAX: case F_MIN:
    {
        double r = id == F_MAX ? -INFINITY : INFINITY;
        for (int i = 0; i < n; i++)
        {
            double v = tonum(a[i]);
            if (isnan(v)) return NUMV(NAN);
            if (id == F_MAX ? v > r : v < r) r = v;
        }
        return NUMV(r);
    }
    case F_HYPOT: { double s = 0; for (int i = 0; i < n; i++) { double v = tonum(a[i]); s += v * v; } return NUMV(sqrt(s)); }
    case F_RANDOM: return NUMV(rnd01());
    case F_ARRAY:
        if (n == 1 && a[0].t == T_NUM)
        {
            if (!(x >= 0 && x == floor(x))) ERR("Wrong list length");
            return arr_val(new_arr((uint32_t)x, UNDV));
        }
        else
        {
            arr_t *r = new_arr(n, UNDV);
            for (int i = 0; i < n; i++) r->v[i] = a[i];
            return arr_val(r);
        }
    case F_I8: case F_U8: case F_I16: case F_U16: case F_I32: case F_U32: case F_F32: case F_F64:
    {
        uint32_t len = 0;
        arr_t *src = n > 0 && a[0].t == T_ARR ? a[0].a : NULL;
        if (src) len = src->len;
        else if (x >= 0 && x == floor(x)) len = (uint32_t)x;
        arr_t *r = new_arr(len, NUMV(0));
        r->ty = id - F_I8 + 1;
        if (src) for (uint32_t i = 0; i < len; i++) r->v[i] = typed(r, src->v[i]);
        return arr_val(r);
    }
    case F_NUMBER: return NUMV(n ? x : 0);
    case F_STRING: return n ? tostr(a[0]) : str_c("");
    case F_PARSEINT: case F_PARSEFLOAT:
    {
        if (n < 1) return NUMV(NAN);
        val_t s = tostr(a[0]);
        char b[80];
        str_to_c(s.s, b, sizeof(b));
        char *e;
        double d;
        if (id == F_PARSEINT)
        {
            int base = n > 1 ? to_i32(tonum(a[1])) : 10;
            long long v = strtoll(b, &e, base ? base : 10);
            d = (double)v;
        }
        else d = strtod(b, &e);
        return NUMV(e == b ? NAN : d);
    }
    case F_ISNAN: return NUMV(isnan(x));
    case F_ISFINITE: return NUMV(isfinite(x));
    case F_FROMCHARCODE:
    {
        bool wide = false;
        for (int i = 0; i < n; i++) if ((uint16_t)to_i32(tonum(a[i])) > 255) wide = true;
        str_t *s = new_str(n, wide);
        for (int i = 0; i < n; i++)
        {
            uint16_t c = (uint16_t)to_i32(tonum(a[i]));
            if (wide) ((uint16_t *)s->d)[i] = c; else ((uint8_t *)s->d)[i] = c;
        }
        return str_val(s);
    }
    }
    return UNDV;
}

// ------------------------------------------------------------------ running

static val_t ev(int i);
static int exec(int i);
enum { C_NORM, C_BRK, C_CONT, C_RET };

static inline void tick(void) { if (--M->steps < 0) ERR(M->in_sample ? "Too slow: a loop that goes on and on?" : "The start part takes too long"); }

static val_t call_fn(fn_t *f, val_t *args, int argc)
{
    if (++M->cdepth > 1000) ERR("Too many calls inside calls");
    stack_check();
    tick();
    if (M->sp + f->nl + 4 > VS_N) ERR("Too many variables");
    val_t *fr = M->vs + M->sp;
    M->sp += f->nl;
    for (int i = 0; i < f->nl; i++) fr[i] = i < f->np && i < argc ? args[i] : UNDV;
    for (int i = 0; i < f->nh; i++) { fr[f->hs[i]].t = T_FUN; fr[f->hs[i]].f = f->hf[i]; }
    val_t *ofp = M->fp, *off = f->frame;
    M->fp = fr;
    f->frame = fr;
    val_t r = UNDV;
    if (f->expr) r = ev(f->body);
    else if (exec(f->body) == C_RET) r = M->ret;
    M->fp = ofp;
    f->frame = off;
    M->sp -= f->nl;
    M->cdepth--;
    return r;
}

static val_t call_val(val_t f, val_t *args, int argc)
{
    if (f.t == T_FUN) return call_fn(f.f, args, argc);
    if (f.t == T_NAT) return native(f.id, args, argc);
    ERR("That is not a function");
}

static bool callable(val_t v) { return v.t == T_FUN || v.t == T_NAT; }

static NOINLINE val_t call_method(val_t o, int at, val_t *a, int n)
{
    if (o.t == T_OBJ)
    {
        int i = obj_find(o.o, at);
        if (i >= 0 && callable(o.o->v[i])) return call_val(o.o->v[i], a, n);
    }
    double x = n > 0 ? tonum(a[0]) : 0;
    if (o.t == T_STR)
    {
        const str_t *s = o.s;
        switch (at)
        {
        case A_CHARCODEAT:
        {
            double i = trunc(isnan(x) ? 0 : x);
            return NUMV(i >= 0 && i < s->len ? (double)sch(s, (uint32_t)i) : NAN);
        }
        case A_CHARAT: { double i = trunc(isnan(x) ? 0 : x); return i >= 0 && i < s->len ? get_index(o, NUMV(i)) : str_c(""); }
        }
    }
    if (o.t == T_ARR)
    {
        arr_t *ar = o.a;
        switch (at)
        {
        case A_PUSH:
            for (int i = 0; i < n; i++) { arr_resize(ar, ar->len + 1); ar->v[ar->len - 1] = keep(ar, typed(ar, a[i])); }
            return NUMV(ar->len);
        case A_POP: return ar->len ? ar->v[--ar->len] : UNDV;
        case A_FILL:
        {
            val_t v = keep(ar, typed(ar, n ? a[0] : UNDV));
            for (uint32_t i = 0; i < ar->len; i++) ar->v[i] = v;
            return o;
        }
        case A_INDEXOF: case A_INCLUDES:
            for (uint32_t i = 0; i < ar->len; i++)
                if (strict_eq(ar->v[i], n ? a[0] : UNDV)) return NUMV(at == A_INCLUDES ? 1 : (double)i);
            return NUMV(at == A_INCLUDES ? 0 : -1);
        case A_SLICE:
        {
            double len = ar->len, b = n > 0 ? trunc(tonum(a[0])) : 0, e = n > 1 ? trunc(tonum(a[1])) : len;
            if (isnan(b)) b = 0;
            if (isnan(e)) e = 0;
            if (b < 0) b = fmax(len + b, 0);
            if (e < 0) e = fmax(len + e, 0);
            if (b > len) b = len;
            if (e > len) e = len;
            uint32_t c = e > b ? (uint32_t)(e - b) : 0;
            arr_t *r = new_arr(c, UNDV);
            for (uint32_t i = 0; i < c; i++) r->v[i] = ar->v[(uint32_t)b + i];
            return arr_val(r);
        }
        case A_JOIN:
        {
            val_t sep = n ? tostr(a[0]) : str_c(",");
            val_t r = str_c("");
            for (uint32_t i = 0; i < ar->len; i++)
            {
                if (i) r = concat(r, sep);
                if (ar->v[i].t != T_UND) r = concat(r, tostr(ar->v[i]));
            }
            return r;
        }
        case A_MAP: case A_FOREACH: case A_FILTER: case A_SOME: case A_EVERY:
        {
            if (!n || !callable(a[0])) ERR(".%s needs a function", M->an[at]);
            arr_t *r = at == A_MAP ? new_arr(ar->len, UNDV) : at == A_FILTER ? new_arr(0, UNDV) : NULL;
            for (uint32_t i = 0; i < ar->len; i++)
            {
                val_t args[3] = {ar->v[i], NUMV(i), o};
                val_t v = call_val(a[0], args, 3);
                if (at == A_MAP) r->v[i] = v;
                else if (at == A_FILTER && truthy(v)) { arr_resize(r, r->len + 1); r->v[r->len - 1] = ar->v[i]; }
                else if (at == A_SOME && truthy(v)) return NUMV(1);
                else if (at == A_EVERY && !truthy(v)) return NUMV(0);
            }
            return r ? arr_val(r) : at == A_SOME ? NUMV(0) : at == A_EVERY ? NUMV(1) : UNDV;
        }
        case A_REDUCE:
        {
            if (!n || !callable(a[0])) ERR(".reduce needs a function");
            uint32_t i = 0;
            val_t acc;
            if (n > 1) acc = a[1];
            else { if (!ar->len) ERR(".reduce of an empty list"); acc = ar->v[0]; i = 1; }
            for (; i < ar->len; i++) { val_t args[4] = {acc, ar->v[i], NUMV(i), o}; acc = call_val(a[0], args, 4); }
            return acc;
        }
        }
    }
    if (o.t == T_UND) ERR("Can't use .%s() of undefined", M->an[at]);
    ERR(".%s() doesn't work here", M->an[at]);
}

static NOINLINE val_t do_call(const node_t *k)
{
    int base = M->sp;
    const node_t *c = &M->N[k->a];
    val_t thisv = UNDV, f = UNDV;
    bool method = c->op == N_MEMBER;
    if (method) thisv = ev(c->a);
    else f = ev(k->a);
    int argc = 0;
    for (int a = k->b; a >= 0; a = M->N[a].nx)
    {
        if (M->sp >= VS_N - 4) ERR("Too many variables");
        val_t v = ev(a);
        M->vs[M->sp++] = v;
        argc++;
    }
    val_t *args = M->vs + base;
    val_t r = method ? call_method(thisv, c->u.i, args, argc) : call_val(f, args, argc);
    M->sp = base;
    return r;
}

static val_t *var_slot(const node_t *t)
{
    if (t->op == N_GLOB) return &M->glob[t->a];
    if (t->op == N_LOC) return &M->fp[t->a];
    if (t->op == N_UP) { fn_t *f = t->u.p; return f->frame ? &f->frame[t->a] : NULL; }
    return NULL;
}

static NOINLINE val_t do_assign(const node_t *k)
{
    const node_t *t = &M->N[k->a];
    switch (t->op)
    {
    case N_GLOB: case N_LOC: case N_UP:
    {
        val_t v;
        if (k->k)
        {
            val_t *s = var_slot(t);
            val_t old = s ? *s : UNDV;
            v = binop(k->k, old, ev(k->b));
        }
        else v = ev(k->b);
        val_t *s = var_slot(t);
        if (!s) return v;
        if (t->op == N_GLOB && M->in_sample && (v.t == T_STR || v.t == T_ARR || v.t == T_OBJ) && in_scr(v.a)) v = promote(v, 0);
        *s = v;
        return v;
    }
    case N_MEMBER:
    {
        val_t o = ev(t->a);
        val_t v = k->k ? binop(k->k, get_prop(o, t->u.i), ev(k->b)) : ev(k->b);
        set_prop(o, t->u.i, v);
        return v;
    }
    case N_INDEX:
    {
        val_t o = ev(t->a), key = ev(t->b);
        val_t v = k->k ? binop(k->k, get_index(o, key), ev(k->b)) : ev(k->b);
        set_index(o, key, v);
        return v;
    }
    case N_UNK: ERR("I don't know '%s'", M->an[t->u.i]);
    }
    ERR("Can't give that a value");
}

static NOINLINE val_t do_inc(const node_t *k)   // k->k: 1 = after (x++), 2 = down (x--)
{
    const node_t *t = &M->N[k->a];
    double d = k->k & 2 ? -1 : 1, old;
    switch (t->op)
    {
    case N_GLOB: case N_LOC: case N_UP:
    {
        val_t *s = var_slot(t);
        if (!s) return NUMV(NAN);
        old = tonum(*s);
        *s = NUMV(old + d);
        break;
    }
    case N_MEMBER: { val_t o = ev(t->a); old = tonum(get_prop(o, t->u.i)); set_prop(o, t->u.i, NUMV(old + d)); break; }
    case N_INDEX: { val_t o = ev(t->a), key = ev(t->b); old = tonum(get_index(o, key)); set_index(o, key, NUMV(old + d)); break; }
    case N_UNK: ERR("I don't know '%s'", M->an[t->u.i]);
    default: ERR("Can't change that");
    }
    return NUMV(k->k & 1 ? old : old + d);
}

static NOINLINE val_t do_array(const node_t *k)
{
    arr_t *a = new_arr(k->c, UNDV);
    int i = 0;
    for (int e = k->b; e >= 0; e = M->N[e].nx) a->v[i++] = ev(e);
    return arr_val(a);
}
static NOINLINE val_t do_object(const node_t *k)
{
    obj_t *o = new_obj();
    for (int e = k->b; e >= 0; e = M->N[e].nx) obj_set(o, M->N[e].u.i, ev(M->N[e].a));
    return obj_val(o);
}
static NOINLINE val_t do_typeof(const node_t *k)
{
    const node_t *t = &M->N[k->a];
    if (t->op == N_UNK) return str_c("undefined");
    val_t v = ev(k->a);
    static const char *const names[] = {"undefined", "number", "string", "object", "object", "function", "function"};
    return str_c(names[v.t]);
}

static val_t ev(int i)
{
    const node_t *k = &M->N[i];
    if (++M->edepth > MAX_EDEPTH) ERR("Too deep: too many things inside each other");
    stack_check();
    val_t r;
    switch (k->op)
    {
    case N_NUM: r = NUMV(k->u.n); break;
    case N_CONST: r = *(const val_t *)k->u.p; break;
    case N_UND: r = UNDV; break;
    case N_GLOB: r = M->glob[k->a]; break;
    case N_LOC: r = M->fp[k->a]; break;
    case N_UP: { fn_t *f = k->u.p; r = f->frame ? f->frame[k->a] : UNDV; break; }
    case N_NAT: r.t = T_NAT; r.id = k->u.i; r.n = 0; break;
    case N_JX: r = NUMV(mj_x); break;
    case N_JY: r = NUMV(mj_y); break;
    case N_UNK: ERR("I don't know '%s'", M->an[k->u.i]);
    case N_FUNC: r.t = T_FUN; r.id = 0; r.f = k->u.p; break;
    case N_NEG: r = NUMV(-tonum(ev(k->a))); break;
    case N_POS: r = NUMV(tonum(ev(k->a))); break;
    case N_NOT: r = NUMV(!truthy(ev(k->a))); break;
    case N_BNOT: r = NUMV(~to_i32(tonum(ev(k->a)))); break;
    case N_VOID: ev(k->a); r = UNDV; break;
    case N_TYPEOF: r = do_typeof(k); break;
    case N_BIN:
    {
        val_t a = ev(k->a), b = ev(k->b);
        r = a.t == T_NUM && b.t == T_NUM ? NUMV(numop(k->k, a.n, b.n)) : binop(k->k, a, b);
        break;
    }
    case N_LAND: r = ev(k->a); if (truthy(r)) r = ev(k->b); break;
    case N_LOR: r = ev(k->a); if (!truthy(r)) r = ev(k->b); break;
    case N_NULLISH: r = ev(k->a); if (r.t == T_UND) r = ev(k->b); break;
    case N_COND: r = truthy(ev(k->a)) ? ev(k->b) : ev(k->c); break;
    case N_SEQ: r = UNDV; for (int e = k->a; e >= 0; e = M->N[e].nx) r = ev(e); break;
    case N_ASSIGN: r = do_assign(k); break;
    case N_INC: r = do_inc(k); break;
    case N_MEMBER: r = get_prop(ev(k->a), k->u.i); break;
    case N_INDEX: { val_t o = ev(k->a); r = get_index(o, ev(k->b)); break; }
    case N_CALL: r = do_call(k); break;
    case N_ARRAY: r = do_array(k); break;
    case N_OBJECT: r = do_object(k); break;
    default: ERR("Can't work this out (%d)", k->op);
    }
    M->edepth--;
    return r;
}

static NOINLINE void set_target(int t, val_t v)   // for (x of list)
{
    const node_t *n = &M->N[t];
    val_t *s = var_slot(n);
    if (!s) { if (n->op == N_UNK) ERR("I don't know '%s'", M->an[n->u.i]); return; }
    if (n->op == N_GLOB) v = keep(M->glob, v);
    *s = v;
}

static int exec(int i)
{
    const node_t *k = &M->N[i];
    if (++M->edepth > MAX_EDEPTH) ERR("Too deep: too many things inside each other");
    stack_check();
    int c = C_NORM;
    switch (k->op)
    {
    case N_BLOCK:
        for (int s = k->a; s >= 0; s = M->N[s].nx) if ((c = exec(s)) != C_NORM) break;
        break;
    case N_EXPR: ev(k->a); break;
    case N_EMPTY: break;
    case N_IF:
        if (truthy(ev(k->a))) c = exec(k->b);
        else if (k->c >= 0) c = exec(k->c);
        break;
    case N_FOR:
        if (k->a >= 0) exec(k->a);
        for (;;)
        {
            if (k->b >= 0 && !truthy(ev(k->b))) break;
            tick();
            int r = exec(k->u.i);
            if (r == C_BRK) break;
            if (r == C_RET) { c = r; break; }
            if (k->c >= 0) ev(k->c);
        }
        break;
    case N_FOROF:
    {
        val_t list = ev(k->b);
        if (list.t != T_ARR && list.t != T_STR) ERR("for ... of needs a list");
        for (uint32_t j = 0; j < (list.t == T_ARR ? list.a->len : list.s->len); j++)
        {
            tick();
            set_target(k->a, get_index(list, NUMV(j)));
            int r = exec(k->c);
            if (r == C_BRK) break;
            if (r == C_RET) { c = r; break; }
        }
        break;
    }
    case N_WHILE:
        while (truthy(ev(k->a)))
        {
            tick();
            int r = exec(k->b);
            if (r == C_BRK) break;
            if (r == C_RET) { c = r; break; }
        }
        break;
    case N_DO:
        do
        {
            tick();
            int r = exec(k->a);
            if (r == C_BRK) break;
            if (r == C_RET) { c = r; break; }
        } while (truthy(ev(k->b)));
        break;
    case N_BREAK: c = C_BRK; break;
    case N_CONT: c = C_CONT; break;
    case N_RET: M->ret = k->a >= 0 ? ev(k->a) : UNDV; c = C_RET; break;
    default: ev(i); break;
    }
    M->edepth--;
    return c;
}

// ------------------------------------------------------------------ reading the text

static void perr(const char *fmt, ...) __attribute__((noreturn, format(printf, 1, 2)));
static void perr(const char *fmt, ...)
{
    char m[80];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(m, sizeof(m), fmt, ap);
    va_end(ap);
    const char *at = M->tk.s ? M->tk.s : M->p;
    int line = 1, col = 1;
    bool multi = false;
    for (const char *q = M->src; q < M->end; q++) if (*q == '\n') { multi = true; break; }
    for (const char *q = M->src; q < at && q < M->end; q++) { if (*q == '\n') { line++; col = 1; } else col++; }
    if (multi) snprintf(M->err, sizeof(M->err), "Line %d: %s", line, m);
    else snprintf(M->err, sizeof(M->err), "%s (at letter %d)", m, col);
    longjmp(M->jb, 1);
}

static const char *skip_space(const char *p, const char *e)
{
    for (;;)
    {
        while (p < e && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == '\v' || *p == '\f')) p++;
        if (p + 1 < e && p[0] == '/' && p[1] == '/') { while (p < e && *p != '\n') p++; continue; }
        if (p + 1 < e && p[0] == '/' && p[1] == '*')
        {
            p += 2;
            while (p + 1 < e && !(p[0] == '*' && p[1] == '/')) p++;
            p = p + 1 < e ? p + 2 : e;
            continue;
        }
        if (p + 1 < e && (uint8_t)p[0] == 0xC2 && (uint8_t)p[1] == 0xA0) { p += 2; continue; }               // a space that doesn't break
        if (p + 2 < e && (uint8_t)p[0] == 0xEF && (uint8_t)p[1] == 0xBB && (uint8_t)p[2] == 0xBF) { p += 3; continue; }   // (Notepad's mark)
        return p;
    }
}

static bool name_start(char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_' || c == '$'; }
static bool name_char(char c) { return name_start(c) || (c >= '0' && c <= '9'); }

static const char *const PUNCT[] = {">>>=", "...", "===", "!==", ">>>", "**=", "<<=", ">>=", "&&=", "||=", "?\?=",
    "=>", "==", "!=", "<=", ">=", "&&", "||", "??", "++", "--", "+=", "-=", "*=", "/=", "%=", "&=", "|=", "^=", "**",
    "<<", ">>", NULL};

static void lex(void)
{
    const char *p = skip_space(M->p, M->end), *e = M->end;
    M->tk.s = p;
    if (p >= e) { M->tk.k = K_EOF; M->tk.e = p; M->p = p; return; }
    char c = *p;
    if ((c >= '0' && c <= '9') || (c == '.' && p + 1 < e && p[1] >= '0' && p[1] <= '9'))
    {
        double v = 0;
        const char *q = p;
        if (c == '0' && p + 1 < e && (p[1] == 'x' || p[1] == 'X' || p[1] == 'b' || p[1] == 'B' || p[1] == 'o' || p[1] == 'O'))
        {
            int base = (p[1] | 32) == 'x' ? 16 : (p[1] | 32) == 'b' ? 2 : 8;
            q = p + 2;
            for (; q < e; q++)
            {
                int d = *q >= '0' && *q <= '9' ? *q - '0' : (*q | 32) >= 'a' && (*q | 32) <= 'f' ? (*q | 32) - 'a' + 10 : *q == '_' ? -2 : -1;
                if (d == -2) continue;
                if (d < 0 || d >= base) break;
                v = v * base + d;
            }
        }
        else
        {
            char b[64];
            int n = 0;
            while (q < e && n < 63 && ((*q >= '0' && *q <= '9') || *q == '.' || *q == '_' || *q == 'e' || *q == 'E' ||
                                       ((*q == '+' || *q == '-') && n && (b[n - 1] == 'e' || b[n - 1] == 'E'))))
            {
                if (*q != '_') b[n++] = *q;
                q++;
            }
            b[n] = 0;
            v = strtod(b, NULL);
        }
        if (q < e && *q == 'n') q++;     // (BigInt: just a number here)
        M->tk.k = K_NUM;
        M->tk.n = v;
        M->tk.e = q;
    }
    else if (name_start(c))
    {
        const char *q = p;
        while (q < e && name_char(*q)) q++;
        M->tk.k = K_NAME;
        M->tk.e = q;
    }
    else if (c == '"' || c == '\'' || c == '`')
    {
        const char *q = p + 1;
        while (q < e && *q != c)
        {
            if (*q == '\\') q++;
            else if (c != '`' && (*q == '\n' || *q == '\r')) { M->tk.e = q; perr("A %c is missing at the end of a text", c); }
            else if (c == '`' && *q == '$' && q + 1 < e && q[1] == '{') { M->tk.e = q; perr("${ } in a `text` is not supported"); }
            q++;
        }
        if (q >= e) { M->tk.e = e; perr("A %c is missing at the end of a text", c); }
        M->tk.k = K_STR;
        M->tk.e = q + 1;
    }
    else
    {
        M->tk.k = K_P;
        M->tk.e = p + 1;
        for (int i = 0; PUNCT[i]; i++)
        {
            size_t n = strlen(PUNCT[i]);
            if (p + n <= e && !memcmp(p, PUNCT[i], n)) { M->tk.e = p + n; break; }
        }
        if (M->tk.e == p + 1 && !strchr("{}()[];,<>+-*/%&|^!~?:=.", c))
        {
            if ((uint8_t)c >= 0x80) perr("A strange letter (not plain text)");
            perr("What is '%c'?", c);
        }
    }
    M->p = M->tk.e;
}

static void next(void) { M->prev_end = M->tk.e; lex(); }
static bool is(const char *s)
{
    size_t n = strlen(s);
    return M->tk.k == K_P && (size_t)(M->tk.e - M->tk.s) == n && !memcmp(M->tk.s, s, n);
}
static bool isw(const char *s)
{
    size_t n = strlen(s);
    return M->tk.k == K_NAME && (size_t)(M->tk.e - M->tk.s) == n && !memcmp(M->tk.s, s, n);
}
static bool eat(const char *s) { if (!is(s)) return false; next(); return true; }
static void want(const char *s) { if (!eat(s)) perr("A %s is missing", s); }

// is the next word w? (without moving on)
static bool peek_is(const char *w, bool word)
{
    const char *p = M->p, *pe = M->prev_end;
    __typeof__(M->tk) t = M->tk;
    lex();
    bool r = word ? isw(w) : is(w);
    M->p = p;
    M->prev_end = pe;
    M->tk = t;
    return r;
}

static bool next_is_name(void)
{
    const char *p = M->p, *pe = M->prev_end;
    __typeof__(M->tk) t = M->tk;
    lex();
    bool r = M->tk.k == K_NAME;
    M->p = p;
    M->prev_end = pe;
    M->tk = t;
    return r;
}

static int mk(int op, int a, int b, int c)
{
    if (M->nn >= M->ncap) grow((void **)&M->N, &M->ncap, M->nn + 1, sizeof(node_t));
    node_t *n = &M->N[M->nn];
    memset(n, 0, sizeof(*n));
    n->op = op; n->a = a; n->b = b; n->c = c; n->nx = -1;
    return M->nn++;
}
static int mk_num(double v) { int n = mk(N_NUM, -1, -1, -1); M->N[n].u.n = v; return n; }
static int mk_const(val_t v)
{
    val_t *p = palloc(sizeof(val_t));
    *p = v;
    int n = mk(N_CONST, -1, -1, -1);
    M->N[n].u.p = p;
    return n;
}

static fn_t *new_fn(fn_t *parent)
{
    fn_t *f = palloc(sizeof(fn_t));
    memset(f, 0, sizeof(*f));
    f->parent = parent;
    f->body = -1;
    grow((void **)&M->fns, &M->fncap, M->nfns + 1, sizeof(fn_t *));
    f->idx = M->nfns;
    M->fns[M->nfns++] = f;
    return f;
}
static int find_local(const fn_t *f, int at)
{
    for (int i = 0; i < f->nl; i++) if (f->loc[i] == at) return i;
    return -1;
}
static int declare(fn_t *f, int at)
{
    int i = find_local(f, at);
    if (i >= 0) return i;
    if (f->nl >= 4000) perr("Too many variables");
    grow((void **)&f->loc, &f->loccap, f->nl + 1, sizeof(int32_t));
    f->loc[f->nl] = at;
    return f->nl++;
}
static void add_pend(fn_t *f, int node)
{
    grow((void **)&f->pend, &f->pendcap, f->npend + 1, sizeof(int32_t));
    f->pend[f->npend++] = node;
}
static int mk_ident(int at, bool assigned)
{
    int n = mk(N_ID, -1, -1, -1);
    M->N[n].u.i = at;
    M->N[n].c = M->cur->idx;
    M->N[n].k = assigned;
    add_pend(M->cur, n);
    return n;
}

static int builtin_node(const char *name, bool math_only)
{
    for (int i = 0; i < F_COUNT; i++)
        if (!strcmp(name, F_NAMES[i]) && (!math_only || i <= F_MATH_LAST) && i != F_FROMCHARCODE)
        {
            int n = mk(N_NAT, -1, -1, -1);
            M->N[n].u.i = i;
            return n;
        }
    for (unsigned i = 0; i < sizeof(CONSTS) / sizeof(CONSTS[0]); i++)
        if (!strcmp(name, CONSTS[i].name)) return mk_num(CONSTS[i].v);
    return -1;
}

// a function is read: look up its names
static void resolve(fn_t *f)
{
    for (int j = 0; j < f->npend; j++)
    {
        int idx = f->pend[j];
        node_t *n = &M->N[idx];
        int slot = find_local(f, n->u.i);
        if (slot < 0) { add_pend(f->parent, idx); continue; }
        n = &M->N[idx];
        if (n->c == f->idx) { n->op = N_LOC; n->a = slot; }
        else { n->op = N_UP; n->a = slot; n->u.p = f; }
    }
    BIG_FREE(f->pend);
    f->pend = NULL;
    f->npend = f->pendcap = 0;
}
static void resolve_main(void)
{
    fn_t *f = M->main;
    for (int j = 0; j < f->npend; j++)       // a name that gets a value somewhere = a global variable
    {
        node_t *n = &M->N[f->pend[j]];
        if (n->k) declare(f, n->u.i);
    }
    for (int j = 0; j < f->npend; j++)
    {
        node_t *n = &M->N[f->pend[j]];
        int at = n->u.i;
        int slot = find_local(f, at);
        if (slot >= 0) { n->op = N_GLOB; n->a = slot; continue; }
        const char *name = M->an[at];
        if (!strcmp(name, "x")) { n->op = N_JX; M->uses_xy = true; continue; }
        if (!strcmp(name, "y")) { n->op = N_JY; M->uses_xy = true; continue; }
        int idx = f->pend[j];
        int b = builtin_node(name, false);                   // (this can move M->N: use idx)
        if (b >= 0) { M->N[idx] = M->N[b]; M->nn--; continue; }   // (b is the last node: take it over)
        M->N[idx].op = N_UNK;                                       // a mistake when it is worked out (like JavaScript)
    }
    BIG_FREE(f->pend);
    f->pend = NULL;
    f->npend = 0;
}

static int p_expr(void);
static int p_assign(void);
static int p_stmt(void);
static int p_function(bool arrow, bool decl);

static void nest_in(void)
{
    char probe;
    if (++M->nest > MAX_NEST || (uintptr_t)&probe < M->stack_low) perr("Too many ( [ { inside each other");
}

// a "text" in the code -> its letters. UTF-8 (how Windows saves it) becomes one letter per character;
// a byte that isn't UTF-8 counts as one letter (Latin-1).
static uint32_t utf8(const char **pp, const char *e)
{
    const uint8_t *p = (const uint8_t *)*pp;
    uint32_t c = p[0];
    int n = c >= 0xF8 ? 0 : c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : c >= 0xC2 ? 1 : 0;
    if (c < 0x80 || !n || (const char *)p + n >= e) { *pp += 1; return c; }
    uint32_t v = c & (0x3F >> n);
    for (int i = 1; i <= n; i++)
    {
        if ((p[i] & 0xC0) != 0x80) { *pp += 1; return c; }
        v = (v << 6) | (p[i] & 0x3F);
    }
    *pp += n + 1;
    return v;
}
static int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : (c | 32) >= 'a' && (c | 32) <= 'f' ? (c | 32) - 'a' + 10 : -1; }

// pass 1 (out = NULL): counts; pass 2: writes. Returns the number of letters (UTF-16 units, like JavaScript).
static uint32_t decode_text(const char *s, const char *e, str_t *out, bool *wide)
{
    uint32_t n = 0;
    char q = *s++;
    e--;   // (the closing quote)
    (void)q;
    while (s < e)
    {
        uint32_t c;
        if (*s == '\\' && s + 1 < e)
        {
            s++;
            char x = *s++;
            switch (x)
            {
            case 'n': c = '\n'; break;
            case 't': c = '\t'; break;
            case 'r': c = '\r'; break;
            case 'b': c = '\b'; break;
            case 'f': c = '\f'; break;
            case 'v': c = '\v'; break;
            case '0': c = 0; break;
            case '\r': if (s < e && *s == '\n') s++; continue;
            case '\n': continue;
            case 'x':
                if (s + 1 < e && hexv(s[0]) >= 0 && hexv(s[1]) >= 0) { c = hexv(s[0]) * 16 + hexv(s[1]); s += 2; }
                else c = 'x';
                break;
            case 'u':
                if (s < e && *s == '{')
                {
                    c = 0;
                    s++;
                    while (s < e && *s != '}' && hexv(*s) >= 0) c = c * 16 + hexv(*s++);
                    if (s < e && *s == '}') s++;
                }
                else if (s + 3 < e && hexv(s[0]) >= 0 && hexv(s[1]) >= 0 && hexv(s[2]) >= 0 && hexv(s[3]) >= 0)
                {
                    c = hexv(s[0]) << 12 | hexv(s[1]) << 8 | hexv(s[2]) << 4 | hexv(s[3]);
                    s += 4;
                }
                else c = 'u';
                break;
            default:
                s--;
                c = utf8(&s, e);
            }
        }
        else c = utf8(&s, e);
        if (c > 0xFFFF)   // two UTF-16 halves
        {
            c -= 0x10000;
            uint32_t hi = 0xD800 + (c >> 10), lo = 0xDC00 + (c & 0x3FF);
            if (out) { ((uint16_t *)out->d)[n] = hi; ((uint16_t *)out->d)[n + 1] = lo; }
            if (wide) *wide = true;
            n += 2;
            continue;
        }
        if (c > 255 && wide) *wide = true;
        if (out) { if (out->wide) ((uint16_t *)out->d)[n] = c; else ((uint8_t *)out->d)[n] = c; }
        n++;
    }
    return n;
}
static val_t text_value(const char *s, const char *e)
{
    bool wide = false;
    uint32_t n = decode_text(s, e, NULL, &wide);
    str_t *st = new_str(n, wide);
    decode_text(s, e, st, NULL);
    if (n > M->biggest) M->biggest = n;
    return str_val(st);
}

static bool is_const_node(int n) { int op = M->N[n].op; return op == N_NUM || op == N_CONST || op == N_UND || op == N_FUNC; }
static val_t const_of(int n)
{
    const node_t *k = &M->N[n];
    if (k->op == N_NUM) return NUMV(k->u.n);
    if (k->op == N_CONST) return *(const val_t *)k->u.p;
    if (k->op == N_FUNC) { val_t v; v.t = T_FUN; v.id = 0; v.f = k->u.p; return v; }
    return UNDV;
}

static const char *const RESERVED[] = {"var", "let", "const", "if", "else", "for", "while", "do", "return", "break",
    "continue", "switch", "case", "default", "throw", "try", "catch", "finally", "class", "import", "export", "in",
    "of", "instanceof", "delete", "yield", "await", "async", NULL};
static bool reserved_tok(void)
{
    if (M->tk.k != K_NAME) return false;
    for (int i = 0; RESERVED[i]; i++) if (isw(RESERVED[i])) return true;
    return false;
}

static int p_array(void)
{
    next();   // [
    int first = -1, last = -1, count = 0, mark = M->nn;
    bool cst = true, hasfn = false;
    while (!is("]"))
    {
        int e;
        if (is(",")) e = mk(N_UND, -1, -1, -1);
        else if (is("...")) perr("... is not supported");
        else e = p_assign();
        if (!is_const_node(e)) cst = false;
        if (M->N[e].op == N_FUNC) hasfn = true;
        if (last >= 0) M->N[last].nx = e; else first = e;
        last = e;
        count++;
        if (!eat(",")) break;
    }
    want("]");
    if (cst)
    {
        arr_t *a = new_arr(count, UNDV);
        int i = 0;
        for (int e = first; e >= 0; e = M->N[e].nx) a->v[i++] = const_of(e);
        if (!hasfn) M->nn = mark;     // the pieces are in the list now: their nodes can go
        return mk_const(arr_val(a));
    }
    return mk(N_ARRAY, -1, first, count);
}

static int p_object(void)
{
    next();   // {
    int first = -1, last = -1, mark = M->nn;
    bool cst = true, hasfn = false;
    while (!is("}"))
    {
        int at;
        char b[64];
        if (M->tk.k == K_NAME) at = atom_n(M->tk.s, M->tk.e - M->tk.s);
        else if (M->tk.k == K_STR) { val_t s = text_value(M->tk.s, M->tk.e); str_to_c(s.s, b, sizeof(b)); at = atom(b); }
        else if (M->tk.k == K_NUM) { num_to_c(M->tk.n, b, sizeof(b)); at = atom(b); }
        else if (is("[")) perr("[name]: in { } is not supported");
        else perr("A name is missing in { }");
        bool shorthand_ok = M->tk.k == K_NAME;
        next();
        int v;
        if (eat(":")) v = p_assign();
        else if (is("(")) perr("name() { } in { } is not supported: write name: () => ...");
        else if (shorthand_ok) v = mk_ident(at, false);
        else perr("A : is missing in { }");
        if (!is_const_node(v)) cst = false;
        if (M->N[v].op == N_FUNC) hasfn = true;
        int pn = mk(N_PROP, v, -1, -1);
        M->N[pn].u.i = at;
        if (last >= 0) M->N[last].nx = pn; else first = pn;
        last = pn;
        if (!eat(",")) break;
    }
    want("}");
    if (cst)
    {
        obj_t *o = new_obj();
        for (int e = first; e >= 0; e = M->N[e].nx) obj_set(o, M->N[e].u.i, const_of(M->N[e].a));
        if (!hasfn) M->nn = mark;
        return mk_const(obj_val(o));
    }
    return mk(N_OBJECT, -1, first, 0);
}

static int p_primary(void)
{
    nest_in();
    int n;
    switch (M->tk.k)
    {
    case K_NUM: n = mk_num(M->tk.n); next(); break;
    case K_STR: n = mk_const(text_value(M->tk.s, M->tk.e)); next(); break;
    case K_NAME:
    {
        if (isw("true")) { n = mk_num(1); next(); break; }
        if (isw("false")) { n = mk_num(0); next(); break; }
        if (isw("null") || isw("undefined") || isw("this")) { n = mk(N_UND, -1, -1, -1); next(); break; }
        if (isw("NaN")) { n = mk_num(NAN); next(); break; }
        if (isw("Infinity")) { n = mk_num(INFINITY); next(); break; }
        if (isw("function")) { n = p_function(false, false); break; }
        if ((isw("Math") || isw("String") || isw("Number")) && peek_is(".", false))
        {
            bool math = isw("Math"), str = isw("String");
            next();
            next();   // .
            if (M->tk.k != K_NAME) perr("A name is missing after .");
            char name[24];
            int len = M->tk.e - M->tk.s;
            snprintf(name, sizeof(name), "%.*s", len, M->tk.s);
            next();
            if (str && !strcmp(name, "fromCharCode")) { n = mk(N_NAT, -1, -1, -1); M->N[n].u.i = F_FROMCHARCODE; break; }
            if (!math) perr("I don't know %s", name);
            n = builtin_node(name, true);
            if (n < 0) perr("Math.%s doesn't exist", name);
            break;
        }
        if (reserved_tok()) perr("'%.*s' can't be here", (int)(M->tk.e - M->tk.s), M->tk.s);
        n = mk_ident(atom_n(M->tk.s, M->tk.e - M->tk.s), false);
        next();
        break;
    }
    case K_P:
        if (is("(")) { next(); n = p_expr(); want(")"); break; }
        if (is("[")) { n = p_array(); break; }
        if (is("{")) { n = p_object(); break; }
        perr("What is '%.*s' doing here?", (int)(M->tk.e - M->tk.s), M->tk.s);
    default:
        perr("It stops too early");
    }
    M->nest--;
    return n;
}

static bool lvalue(int n) { int op = M->N[n].op; return op == N_ID || op == N_MEMBER || op == N_INDEX; }

static int p_postfix(void)
{
    int a = p_primary();
    for (;;)
    {
        if (is("."))
        {
            next();
            if (M->tk.k != K_NAME) perr("A name is missing after .");
            int at = atom_n(M->tk.s, M->tk.e - M->tk.s);
            next();
            int n = mk(N_MEMBER, a, -1, -1);
            M->N[n].u.i = at;
            a = n;
        }
        else if (is("["))
        {
            next();
            int k = p_expr();
            want("]");
            a = mk(N_INDEX, a, k, -1);
        }
        else if (is("("))
        {
            next();
            int first = -1, last = -1, count = 0;
            while (!is(")"))
            {
                if (is("...")) perr("... is not supported");
                int e = p_assign();
                if (last >= 0) M->N[last].nx = e; else first = e;
                last = e;
                count++;
                if (!eat(",")) break;
            }
            want(")");
            a = mk(N_CALL, a, first, count);
        }
        else break;
    }
    if ((is("++") || is("--")) && lvalue(a))
    {
        bool down = is("--");
        next();
        if (M->N[a].op == N_ID) M->N[a].k = 1;
        int n = mk(N_INC, a, -1, -1);
        M->N[n].k = 1 | (down ? 2 : 0);
        a = n;
    }
    return a;
}

static int p_unary(void)
{
    nest_in();
    int r;
    if (is("-") || is("+") || is("!") || is("~"))
    {
        char c = *M->tk.s;
        next();
        int a = p_unary();
        if (M->N[a].op == N_NUM && c != '!')
        {
            double v = M->N[a].u.n;
            M->N[a].u.n = c == '-' ? -v : c == '~' ? (double)~to_i32(v) : v;
            r = a;
        }
        else r = mk(c == '-' ? N_NEG : c == '+' ? N_POS : c == '!' ? N_NOT : N_BNOT, a, -1, -1);
    }
    else if (is("++") || is("--"))
    {
        bool down = is("--");
        next();
        int a = p_unary();
        if (!lvalue(a)) perr("++ / -- needs a variable");
        if (M->N[a].op == N_ID) M->N[a].k = 1;
        r = mk(N_INC, a, -1, -1);
        M->N[r].k = down ? 2 : 0;
    }
    else if (isw("typeof")) { next(); r = mk(N_TYPEOF, p_unary(), -1, -1); }
    else if (isw("void")) { next(); r = mk(N_VOID, p_unary(), -1, -1); }
    else if (isw("new")) { next(); r = p_postfix(); }
    else if (isw("delete")) perr("delete is not supported");
    else
    {
        r = p_postfix();
        if (is("**"))
        {
            next();
            int b = p_unary();
            if (M->N[r].op == N_NUM && M->N[b].op == N_NUM) { M->N[r].u.n = pow(M->N[r].u.n, M->N[b].u.n); }
            else { r = mk(N_BIN, r, b, -1); M->N[r].k = O_POW; }
        }
    }
    M->nest--;
    return r;
}

static int binprec(int *op)
{
    static const struct { const char *s; uint8_t prec, op; } T[] = {
        {"??", 1, 100}, {"||", 2, 101}, {"&&", 3, 102}, {"|", 4, O_OR}, {"^", 5, O_XOR}, {"&", 6, O_AND},
        {"===", 7, O_SEQ}, {"!==", 7, O_SNE}, {"==", 7, O_EQ}, {"!=", 7, O_NE},
        {"<=", 8, O_LE}, {">=", 8, O_GE}, {"<", 8, O_LT}, {">", 8, O_GT},
        {">>>", 9, O_USHR}, {"<<", 9, O_SHL}, {">>", 9, O_SHR}, {"+", 10, O_ADD}, {"-", 10, O_SUB},
        {"*", 11, O_MUL}, {"/", 11, O_DIV}, {"%", 11, O_MOD},
    };
    if (M->tk.k != K_P) return 0;
    for (unsigned i = 0; i < sizeof(T) / sizeof(T[0]); i++)
        if (is(T[i].s)) { *op = T[i].op; return T[i].prec; }
    return 0;
}

static int p_bin(int minp)
{
    int a = p_unary();
    for (;;)
    {
        int op, pr = binprec(&op);
        if (!pr || pr < minp) return a;
        next();
        int b = p_bin(pr + 1);
        if (op >= 100) { a = mk(op == 100 ? N_NULLISH : op == 101 ? N_LOR : N_LAND, a, b, -1); continue; }
        if (M->N[a].op == N_NUM && M->N[b].op == N_NUM)   // 2*3 -> 6 right away
        {
            M->N[a].u.n = numop(op, M->N[a].u.n, M->N[b].u.n);
            if (b == M->nn - 1) M->nn--;
            continue;
        }
        a = mk(N_BIN, a, b, -1);
        M->N[a].k = op;
    }
}

static int p_cond(void)
{
    int c = p_bin(1);
    if (!eat("?")) return c;
    int a = p_assign();
    want(":");
    int b = p_assign();
    return mk(N_COND, c, a, b);
}

// ( ... ) => : look ahead over the ( )
static bool paren_arrow(void)
{
    const char *p = M->tk.s, *e = M->end;
    int depth = 0;
    while (p < e)
    {
        char c = *p;
        if (c == '"' || c == '\'' || c == '`')
        {
            p++;
            while (p < e && *p != c) { if (*p == '\\') p++; p++; }
            p++;
            continue;
        }
        if (c == '/' && p + 1 < e && (p[1] == '/' || p[1] == '*')) { p = skip_space(p, e); continue; }
        if (c == '(') depth++;
        else if (c == ')' && --depth == 0)
        {
            p = skip_space(p + 1, e);
            return p + 1 < e && p[0] == '=' && p[1] == '>';
        }
        p++;
    }
    return false;
}

static int p_assign(void)
{
    if (M->tk.k == K_NAME && !reserved_tok() && peek_is("=>", false)) return p_function(true, false);
    if (is("(") && paren_arrow()) return p_function(true, false);
    if (isw("async")) perr("async is not supported");
    int a = p_cond();
    static const struct { const char *s; uint8_t op; } A[] = {
        {"=", 0}, {"+=", O_ADD}, {"-=", O_SUB}, {"*=", O_MUL}, {"/=", O_DIV}, {"%=", O_MOD}, {"**=", O_POW},
        {"<<=", O_SHL}, {">>=", O_SHR}, {">>>=", O_USHR}, {"&=", O_AND}, {"|=", O_OR}, {"^=", O_XOR},
    };
    if (is("&&=") || is("||=") || is("?\?=")) perr("%.*s is not supported", (int)(M->tk.e - M->tk.s), M->tk.s);
    for (unsigned i = 0; i < sizeof(A) / sizeof(A[0]); i++)
        if (is(A[i].s))
        {
            if (!lvalue(a)) perr("This can't get a value (left of %s)", A[i].s);
            next();
            if (M->N[a].op == N_ID) M->N[a].k = 1;
            int b = p_assign();
            int n = mk(N_ASSIGN, a, b, -1);
            M->N[n].k = A[i].op;
            return n;
        }
    return a;
}

static int p_expr(void)
{
    int a = p_assign();
    if (!is(",")) return a;
    int first = a, last = a;
    while (eat(","))
    {
        int b = p_assign();
        M->N[last].nx = b;
        last = b;
    }
    return mk(N_SEQ, first, -1, -1);
}

static int p_block_until(bool eof)   // statements up to } (or to the end)
{
    int first = -1, last = -1;
    for (;;)
    {
        if (M->tk.k == K_EOF) { if (eof) break; perr("A } is missing"); }
        if (!eof && is("}")) { next(); break; }
        int s = p_stmt();
        if (M->N[s].op == N_EMPTY) continue;
        if (last >= 0) M->N[last].nx = s; else first = s;
        last = s;
    }
    return mk(N_BLOCK, first, -1, -1);
}

static int p_function(bool arrow, bool decl)
{
    fn_t *f = new_fn(M->cur);
    int s0 = M->tk.s - M->src;
    int name = -1;
    if (!arrow)
    {
        next();   // function
        if (M->tk.k == K_NAME) { name = atom_n(M->tk.s, M->tk.e - M->tk.s); next(); }
        want("(");
    }
    else if (M->tk.k == K_NAME)
    {
        declare(f, atom_n(M->tk.s, M->tk.e - M->tk.s));
        f->np = 1;
        next();
        goto arrow_mark;
    }
    else want("(");
    while (!is(")"))
    {
        if (M->tk.k != K_NAME || reserved_tok()) perr("A name is missing in ( )");
        declare(f, atom_n(M->tk.s, M->tk.e - M->tk.s));
        f->np = f->nl;
        next();
        if (is("=")) perr("Default values (a = 1) are not supported");
        if (!eat(",")) break;
    }
    want(")");
arrow_mark:
    if (arrow) want("=>");
    fn_t *outer = M->cur;
    M->cur = f;
    int saved_nest = M->nest;
    if (arrow && !is("{")) { f->body = p_assign(); f->expr = 1; }
    else { want("{"); f->body = p_block_until(false); }
    M->nest = saved_nest;
    f->s0 = s0;
    f->s1 = M->prev_end - M->src;
    M->cur = outer;
    resolve(f);
    if (decl)
    {
        if (name < 0) perr("A function needs a name here");
        int slot = declare(outer, name);
        grow((void **)&outer->hs, &outer->hcap, outer->nh + 1, sizeof(int32_t));
        fn_t **nf = BIG_REALLOC(outer->hf, (size_t)outer->hcap * sizeof(fn_t *));
        if (!nf) ERR("Not enough memory");
        outer->hf = nf;
        outer->hs[outer->nh] = slot;
        outer->hf[outer->nh++] = f;
        return mk(N_EMPTY, -1, -1, -1);
    }
    int n = mk(N_FUNC, -1, -1, -1);
    M->N[n].u.p = f;
    return n;
}

static int p_decls(bool is_let)
{
    int first = -1, last = -1;
    do
    {
        if (M->tk.k != K_NAME || reserved_tok()) perr(M->tk.k == K_P && (is("[") || is("{")) ? "[a, b] = and {a} = are not supported" : "A name is missing");
        int at = atom_n(M->tk.s, M->tk.e - M->tk.s);
        next();
        declare(M->cur, at);
        int asg = -1;
        if (eat("="))
        {
            int id = mk_ident(at, true);
            int v = p_assign();
            asg = mk(N_ASSIGN, id, v, -1);
        }
        else if (is_let) asg = mk(N_ASSIGN, mk_ident(at, true), mk(N_UND, -1, -1, -1), -1);
        if (asg >= 0) { if (last >= 0) M->N[last].nx = asg; else first = asg; last = asg; }
    } while (eat(","));
    if (first < 0) return mk(N_EMPTY, -1, -1, -1);
    return mk(N_EXPR, first == last ? first : mk(N_SEQ, first, -1, -1), -1, -1);
}

static int p_stmt(void)
{
    nest_in();
    int r;
    if (is("{")) { next(); r = p_block_until(false); }
    else if (is(";")) { next(); r = mk(N_EMPTY, -1, -1, -1); }
    else if (isw("var") || isw("let") || isw("const"))
    {
        bool let = !isw("var");
        next();
        r = p_decls(let);
        eat(";");
    }
    else if (isw("function") && next_is_name()) r = p_function(false, true);
    else if (isw("if"))
    {
        next();
        want("(");
        int c = p_expr();
        want(")");
        int t = p_stmt(), e = -1;
        if (isw("else")) { next(); e = p_stmt(); }
        r = mk(N_IF, c, t, e);
    }
    else if (isw("for"))
    {
        next();
        want("(");
        int init = -1;
        bool decl = isw("var") || isw("let") || isw("const");
        if (decl) next();
        if (M->tk.k == K_NAME && !reserved_tok() && peek_is("of", true))
        {
            int at = atom_n(M->tk.s, M->tk.e - M->tk.s);
            if (decl) declare(M->cur, at);
            int target = mk_ident(at, true);
            next();
            next();   // of
            int list = p_assign();
            want(")");
            int body = p_stmt();
            r = mk(N_FOROF, target, list, body);
            M->nest--;
            return r;
        }
        if (decl) init = p_decls(!isw("var"));
        else if (!is(";")) init = mk(N_EXPR, p_expr(), -1, -1);
        if (M->tk.k == K_NAME && isw("in")) perr("for ... in is not supported");
        want(";");
        int cond = is(";") ? -1 : p_expr();
        want(";");
        int upd = is(")") ? -1 : p_expr();
        want(")");
        int body = p_stmt();
        r = mk(N_FOR, init, cond, upd);
        M->N[r].u.i = body;
    }
    else if (isw("while"))
    {
        next();
        want("(");
        int c = p_expr();
        want(")");
        r = mk(N_WHILE, c, p_stmt(), -1);
    }
    else if (isw("do"))
    {
        next();
        int b = p_stmt();
        if (!isw("while")) perr("do { } needs while ( ) after it");
        next();
        want("(");
        int c = p_expr();
        want(")");
        eat(";");
        r = mk(N_DO, b, c, -1);
    }
    else if (isw("return"))
    {
        next();
        int a = -1;
        if (!is(";") && !is("}") && M->tk.k != K_EOF) a = p_expr();
        eat(";");
        r = mk(N_RET, a, -1, -1);
    }
    else if (isw("break")) { next(); eat(";"); r = mk(N_BREAK, -1, -1, -1); }
    else if (isw("continue")) { next(); eat(";"); r = mk(N_CONT, -1, -1, -1); }
    else if (isw("switch") || isw("try") || isw("throw") || isw("class"))
        perr("'%.*s' is not supported", (int)(M->tk.e - M->tk.s), M->tk.s);
    else
    {
        r = mk(N_EXPR, p_expr(), -1, -1);
        eat(";");
    }
    M->nest--;
    return r;
}

// ------------------------------------------------------------------ Bytebeat Studio's MIDI songs: played by C

// The code the Studio writes (spaces and line breaks don't matter).
static const char T_FUNC[] =
    "function(time) { var out = 0;"
    " for (var i = 0; i < trM.length; i++) { var tr = trM[i]; for (var j = 0; j < tr.length; j++) { var n = tr[j];"
    " if (time >= n[1] && time < n[2]) { var dur = time - n[1]; var env = min(dur * 80, 1) * min((n[2] - time) * 60, 1);"
    " var freq = 440 * (2 ** ((n[0] - 69) / 12)); out += wav[i % wav.length](dur * freq, dur) * env * (n[3] || 0.8) * 0.22; } } }"
    " for (var i = 0; i < trD.length; i++) { var tr = trD[i]; for (var j = 0; j < tr.length; j++) { var d = tr[j];"
    " if (time >= d[1] && time < d[1] + 0.6) { out += (drm[d[0]] || drm[42])(time - d[1]) * (d[2] || 0.8) * 0.35; } } }"
    " return tanh(out); }";
static const char *const T_WAV[3] = {
    "(p, d) => ((p * 2 % 1) - 0.5) * 0.6 + sin(p * PI * 2) * 0.4",
    "(p, d) => ((p % 1) < 0.5 ? 0.5 : -0.5) * exp(-d * 3)",
    "(p, d) => sin(p * PI * 2) * 0.8",
};
static const char *const T_DRUM[5] = {
    "t => sin(sqrt(t * 28000)) * exp(-t * 14)",
    "t => (sin(t * 1100) * 0.5 + (random() - 0.5) * 0.6) * exp(-t * 18)",
    "t => (random() - 0.5) * 0.45 * exp(-t * 45)",
    "t => (random() - 0.5) * 0.45 * exp(-t * 10)",
    "t => (random() - 0.5) * 0.6 * exp(-t * 3.5)",
};

static bool code_is(const fn_t *f, const char *tmpl)
{
    const char *a = M->src + f->s0, *ae = M->src + f->s1, *b = tmpl;
    for (;;)
    {
        while (a < ae && (*a == ' ' || *a == '\t' || *a == '\n' || *a == '\r')) a++;
        while (*b == ' ') b++;
        if (a >= ae || !*b) return a >= ae && !*b;
        if (*a++ != *b++) return false;
    }
}
static int native_id(val_t f, const char *const *list, int n)
{
    if (f.t != T_FUN) return -1;
    for (int i = 0; i < n; i++) if (code_is(f.f, list[i])) return i;
    return -1;
}
static val_t global_named(const char *name)
{
    int at = atom_find_n(name, strlen(name));
    int slot = at >= 0 ? find_local(M->main, at) : -1;
    return slot >= 0 ? M->glob[slot] : UNDV;
}
static int cmp_note(const void *a, const void *b) { double x = ((const mnote_t *)a)->s, y = ((const mnote_t *)b)->s; return x < y ? -1 : x > y; }
static int cmp_drum(const void *a, const void *b) { double x = ((const mdrum_t *)a)->s, y = ((const mdrum_t *)b)->s; return x < y ? -1 : x > y; }

static void detect_midi(void)
{
    if (M->fnv.t != T_FUN || !code_is(M->fnv.f, T_FUNC)) return;
    val_t trM = global_named("trM"), trD = global_named("trD"), wav = global_named("wav"), drm = global_named("drm");
    if (trM.t != T_ARR || trD.t != T_ARR || wav.t != T_ARR || wav.a->len < 1 || wav.a->len > 16) return;
    midi_t *md = palloc(sizeof(midi_t));
    memset(md, 0, sizeof(*md));
    md->nw = wav.a->len;
    for (int i = 0; i < md->nw; i++) { md->wf[i] = wav.a->v[i]; md->wnat[i] = native_id(md->wf[i], T_WAV, 3); }
    uint32_t total = 0;
    for (uint32_t i = 0; i < trM.a->len; i++) if (trM.a->v[i].t == T_ARR) total += trM.a->v[i].a->len;
    md->n = palloc((total ? total : 1) * sizeof(mnote_t));
    double length = 0;
    for (uint32_t i = 0; i < trM.a->len; i++)
    {
        val_t tr = trM.a->v[i];
        if (tr.t != T_ARR) continue;
        for (uint32_t j = 0; j < tr.a->len; j++)
        {
            val_t nv = tr.a->v[j];
            if (nv.t != T_ARR || nv.a->len < 3) continue;
            mnote_t *n = &md->n[md->nn];
            val_t *v = nv.a->v;
            n->s = tonum(v[1]);
            n->e = tonum(v[2]);
            n->f = 440 * pow(2, (tonum(v[0]) - 69) / 12);
            n->vel = nv.a->len > 3 && truthy(v[3]) ? tonum(v[3]) : 0.8;
            n->w = i % md->nw;
            if (!(n->e > n->s)) continue;
            if (n->e > length) length = n->e;
            md->nn++;
        }
    }
    total = 0;
    for (uint32_t i = 0; i < trD.a->len; i++) if (trD.a->v[i].t == T_ARR) total += trD.a->v[i].a->len;
    md->d = palloc((total ? total : 1) * sizeof(mdrum_t));
    for (uint32_t i = 0; i < trD.a->len; i++)
    {
        val_t tr = trD.a->v[i];
        if (tr.t != T_ARR) continue;
        for (uint32_t j = 0; j < tr.a->len; j++)
        {
            val_t dv = tr.a->v[j];
            if (dv.t != T_ARR || dv.a->len < 2) continue;
            val_t f = drm.t == T_OBJ || drm.t == T_ARR ? get_index(drm, dv.a->v[0]) : UNDV;
            if (!truthy(f) && (drm.t == T_OBJ || drm.t == T_ARR)) f = get_index(drm, NUMV(42));
            if (!callable(f)) continue;
            int k;
            for (k = 0; k < md->ndf; k++) if (md->df[k].f == f.f && md->df[k].t == f.t) break;
            if (k == md->ndf)
            {
                if (k >= 64) continue;
                md->df[k] = f;
                md->dnat[k] = native_id(f, T_DRUM, 5);
                md->ndf++;
            }
            mdrum_t *d = &md->d[md->nd++];
            d->s = tonum(dv.a->v[1]);
            d->vel = dv.a->len > 2 && truthy(dv.a->v[2]) ? tonum(dv.a->v[2]) : 0.8;
            d->k = k;
            if (d->s + 0.6 > length) length = d->s + 0.6;
        }
    }
    qsort(md->n, md->nn, sizeof(mnote_t), cmp_note);
    qsort(md->d, md->nd, sizeof(mdrum_t), cmp_drum);
    md->last = -1;
    M->midi = md;
    M->length = length;
    snprintf(M->info, sizeof(M->info), "MIDI song: %d instrument%s, %d notes%s", (int)trM.a->len, trM.a->len == 1 ? "" : "s",
             md->nn, md->nd ? ", drums" : "");
}

static double call_num2(val_t f, double a, double b)
{
    val_t args[2] = {NUMV(a), NUMV(b)};
    return tonum(call_val(f, args, 2));
}

static double midi_sample(double t)
{
    midi_t *md = M->midi;
    if (t < md->last) { md->next = md->dnext = md->nact = md->ndact = 0; }
    md->last = t;
    while (md->next < md->nn && md->n[md->next].s <= t)
    {
        if (t < md->n[md->next].e && md->nact < MAXACT) md->act[md->nact++] = md->next;
        md->next++;
    }
    while (md->dnext < md->nd && md->d[md->dnext].s <= t)
    {
        if (t < md->d[md->dnext].s + 0.6 && md->ndact < MAXACT) md->dact[md->ndact++] = md->dnext;
        md->dnext++;
    }
    // single precision (the P4 does float math in hardware, double math slowly in software)
    float out = 0;
    for (int i = 0; i < md->nact;)
    {
        const mnote_t *n = &md->n[md->act[i]];
        if (t >= n->e) { md->act[i] = md->act[--md->nact]; continue; }
        double dd = t - n->s, pd = dd * n->f;
        float dur = (float)dd, ph = (float)(pd - (double)(int64_t)pd);   // the phase 0..1 (p % 1)
        float env = fminf(dur * 80, 1) * fminf((float)(n->e - t) * 60, 1), w;
        switch (md->wnat[n->w])
        {
        case 0: { float p2 = ph * 2; w = (p2 - (int)p2 - 0.5f) * 0.6f + sinf(ph * (float)(M_PI * 2)) * 0.4f; break; }
        case 1: w = (ph < 0.5f ? 0.5f : -0.5f) * expf(-dur * 3); break;
        case 2: w = sinf(ph * (float)(M_PI * 2)) * 0.8f; break;
        default: w = (float)call_num2(md->wf[n->w], pd, dd); M->scr_used = 0;
        }
        out += w * env * (float)n->vel * 0.22f;
        i++;
    }
    for (int i = 0; i < md->ndact;)
    {
        const mdrum_t *d = &md->d[md->dact[i]];
        double xd = t - d->s;
        if (xd >= 0.6) { md->dact[i] = md->dact[--md->ndact]; continue; }
        float x = (float)xd, w;
        switch (md->dnat[d->k])
        {
        case 0: w = sinf(sqrtf(x * 28000)) * expf(-x * 14); break;
        case 1: w = (sinf(x * 1100) * 0.5f + ((float)rnd01() - 0.5f) * 0.6f) * expf(-x * 18); break;
        case 2: w = ((float)rnd01() - 0.5f) * 0.45f * expf(-x * 45); break;
        case 3: w = ((float)rnd01() - 0.5f) * 0.45f * expf(-x * 10); break;
        case 4: w = ((float)rnd01() - 0.5f) * 0.6f * expf(-x * 3.5f); break;
        default: w = (float)call_num2(md->df[d->k], xd, 0); M->scr_used = 0;
        }
        out += w * (float)d->vel * 0.35f;
        i++;
    }
    return tanhf(out);
}

// ------------------------------------------------------------------ outside

static void free_all(mj_t *m)
{
    for (chunk_t *c = m->perm, *n; c; c = n) { n = c->next; BIG_FREE(c); }
    m->perm = NULL;
    for (int i = 0; i < m->nfns; i++)
    {
        fn_t *f = m->fns[i];
        BIG_FREE(f->loc); BIG_FREE(f->pend); BIG_FREE(f->hs); BIG_FREE(f->hf);
    }
    BIG_FREE(m->fns); BIG_FREE(m->N); BIG_FREE(m->an); BIG_FREE(m->anext); BIG_FREE(m->ahead);
    BIG_FREE(m->vs); BIG_FREE(m->scr);
}

void mj_free(mj_t *m)
{
    if (!m) return;
    free_all(m);
    BIG_FREE(m);
}

static mj_t *new_mj(void)
{
    mj_t *m = BIG_ALLOC(sizeof(mj_t));
    if (!m) return NULL;
    memset(m, 0, sizeof(*m));
    m->ahead = BIG_ALLOC(AHASH * sizeof(int32_t));
    m->vs = BIG_ALLOC(VS_N * sizeof(val_t));
    m->scr = BIG_ALLOC(SCR_SIZE);
    if (!m->ahead || !m->vs || !m->scr) { mj_free(m); return NULL; }
    for (int i = 0; i < AHASH; i++) m->ahead[i] = -1;
    return m;
}

static void recover(void)
{
    M->sp = 0;
    M->edepth = M->cdepth = 0;
    M->fp = M->glob;
    for (int i = 0; i < M->nfns; i++) M->fns[i]->frame = NULL;
    if (M->main) M->main->frame = M->glob;
    M->in_sample = false;
    M->scr_used = 0;
}

static bool has_return(const char *s, size_t len)
{
    for (size_t i = 0; i + 6 <= len; i++)
        if (!memcmp(s + i, "return", 6) && (i == 0 || !name_char(s[i - 1])) && (i + 6 == len || !name_char(s[i + 6]))) return true;
    return false;
}

static bool compile(mj_t *m, const char *src, size_t len, int mode, int rate)
{
    M = m;
    m->mode = mode;
    m->rate = rate;
    m->src = src;
    m->end = src + len;
    m->p = src;
    m->tk.s = NULL;
    char here;
    m->stack_low = (uintptr_t)&here - STACK_BUDGET;
    if (setjmp(m->jb)) { recover(); return false; }
    for (int i = 0; i < A_KNOWN; i++) atom(KNOWN_ATOMS[i]);
    m->main = new_fn(NULL);
    m->cur = m->main;
    if (mode != MJ_FUNC) m->t_slot = declare(m->main, atom("t"));
    lex();
    int body;
    if (mode == MJ_FUNC) body = p_block_until(true);
    else
    {
        body = p_expr();
        while (eat(";")) {}
        if (m->tk.k != K_EOF) perr("Something is left over");
    }
    m->main->body = body;
    m->cur = NULL;
    resolve_main();
    m->glob = palloc((m->main->nl ? m->main->nl : 1) * sizeof(val_t));
    for (int i = 0; i < m->main->nl; i++) m->glob[i] = UNDV;
    m->main->frame = m->fp = m->glob;
    for (int i = 0; i < m->main->nh; i++) { m->glob[m->main->hs[i]].t = T_FUN; m->glob[m->main->hs[i]].f = m->main->hf[i]; }
    if (mode == MJ_FUNC)
    {
        m->steps = INIT_STEPS;
        int c = exec(body);
        if (c != C_RET || !callable(m->ret)) ERR("The code must end with: return function(time) { ... }");
        m->fnv = m->ret;
        if (m->fnv.t == T_FUN) m->fnv.f->frame = NULL;
        detect_midi();
    }
    m->src = m->end = m->p = NULL;   // the text may go now
    return true;
}

mj_t *mj_load(const char *src, size_t len, int mode, int rate, char *err, int errlen)
{
    if (mode == MJ_AUTO) mode = has_return(src, len) ? MJ_FUNC : MJ_BYTE;
    mj_t *m = new_mj();
    if (!m) { snprintf(err, errlen, "Not enough memory"); return NULL; }
    if (compile(m, src, len, mode, rate)) { err[0] = 0; return m; }
    // a bytebeat that doesn't work as one formula but has "return": maybe it is code
    if (mode != MJ_FUNC && has_return(src, len))
    {
        char first[100];
        snprintf(first, sizeof(first), "%s", m->err);
        mj_free(m);
        m = new_mj();
        if (m && compile(m, src, len, MJ_FUNC, rate)) { err[0] = 0; return m; }
        snprintf(err, errlen, "%s", first);
        mj_free(m);
        return NULL;
    }
    snprintf(err, errlen, "%s", m->err);
    mj_free(m);
    return NULL;
}

double mj_sample(mj_t *m, double t)
{
    M = m;
    if (setjmp(m->jb))
    {
        snprintf(m->rterr, sizeof(m->rterr), "%s", m->err);
        recover();
        return NAN;
    }
    char here;
    m->stack_low = (uintptr_t)&here - STACK_BUDGET;
    m->scr_used = 0;
    m->in_sample = true;
    m->steps = SAMPLE_STEPS;
    double r;
    if (m->midi) r = midi_sample(t);
    else if (m->mode == MJ_FUNC)
    {
        val_t a[2] = {NUMV(t), NUMV(m->rate)};
        r = tonum(call_val(m->fnv, a, 2));
    }
    else
    {
        m->glob[m->t_slot] = NUMV(t);
        r = tonum(ev(m->main->body));
    }
    m->in_sample = false;
    return r;
}

int mj_mode(const mj_t *m) { return m->mode; }
bool mj_uses_xy(const mj_t *m) { return m->uses_xy; }
const char *mj_info(const mj_t *m) { return m->info; }
double mj_length(const mj_t *m) { return m->length; }
bool mj_native(const mj_t *m) { return m->midi != NULL; }
uint32_t mj_biggest_text(const mj_t *m) { return m->biggest; }
const char *mj_runtime_error(mj_t *m)
{
    static char e[100];
    snprintf(e, sizeof(e), "%s", m->rterr);
    m->rterr[0] = 0;
    return e;
}

// ------------------------------------------------------------------ tests (on the device: Math Music in test mode)

static int fails;
static void check(const char *name, int mode, const char *code, int calls, double t, double want)
{
    char err[100];
    int64_t t0 = now_us();
    mj_t *m = mj_load(code, strlen(code), mode, 8000, err, sizeof(err));
    double got = NAN;
    if (m) for (int i = 0; i < calls; i++) got = mj_sample(m, t);
    bool ok = isnan(want) ? isnan(got) : fabs(got - want) <= 1e-9 * fmax(1, fabs(want));
    if (!m && isnan(want) && !strcmp(name, "parse error")) ok = true;
    printf("MJTEST %s %-22s got %.12g want %.12g %s%s (%d us)\n", ok ? "ok  " : "FAIL", name, got, want,
           m ? "" : "load: ", m ? (m->rterr[0] ? m->rterr : "") : err, (int)(now_us() - t0));
    if (!ok) fails++;
    mj_free(m);
}

static const char MIDI_TEST[] =
    "var trM = [[[69,0,1,0.5],[72,0.2,0.9,0]],[[60,0.1,2,1]]];\n"
    "var trD = [[[36,0.5,1],[42,0.55,0.7]]];\n"
    "var wav = [\n"
    "  (p, d) => ((p * 2 % 1) - 0.5) * 0.6 + sin(p * PI * 2) * 0.4,\n"
    "  (p, d) => ((p % 1) < 0.5 ? 0.5 : -0.5) * exp(-d * 3),\n"
    "  (p, d) => sin(p * PI * 2) * 0.8\n"
    "];\n"
    "var drm = {\n"
    "  36: t => sin(sqrt(t * 28000)) * exp(-t * 14),\n"
    "  38: t => (sin(t * 1100) * 0.5 + (random() - 0.5) * 0.6) * exp(-t * 18),\n"
    "  42: t => (random() - 0.5) * 0.45 * exp(-t * 45),\n"
    "  46: t => (random() - 0.5) * 0.45 * exp(-t * 10),\n"
    "  49: t => (random() - 0.5) * 0.6 * exp(-t * 3.5)\n"
    "};\n\n"
    "return function(time) {\n"
    "  var out = 0;\n"
    "  for (var i = 0; i < trM.length; i++) {\n"
    "    var tr = trM[i];\n"
    "    for (var j = 0; j < tr.length; j++) {\n"
    "      var n = tr[j];\n"
    "      if (time >= n[1] && time < n[2]) {\n"
    "        var dur = time - n[1];\n"
    "        var env = min(dur * 80, 1) * min((n[2] - time) * 60, 1);\n"
    "        var freq = 440 * (2 ** ((n[0] - 69) / 12));\n"
    "        out += wav[i % wav.length](dur * freq, dur) * env * (n[3] || 0.8) * 0.22;\n"
    "      }\n"
    "    }\n"
    "  }\n"
    "  for (var i = 0; i < trD.length; i++) {\n"
    "    var tr = trD[i];\n"
    "    for (var j = 0; j < tr.length; j++) {\n"
    "      var d = tr[j];\n"
    "      if (time >= d[1] && time < d[1] + 0.6) {\n"
    "        out += (drm[d[0]] || drm[42])(time - d[1]) * (d[2] || 0.8) * 0.35;\n"
    "      }\n"
    "    }\n"
    "  }\n"
    "  return tanh(out);\n"
    "};";

int mj_selftest(void)
{
    fails = 0;
    check("bytebeat", MJ_BYTE, "t*(t>>5|t>>8)", 1, 1000, 31000);
    check("and shift", MJ_BYTE, "t & t >> 8", 1, 771, 3);
    check("charCodeAt", MJ_BYTE, "\"ABC\".charCodeAt(t%3)", 1, 4, 66);
    check("utf8 text", MJ_BYTE, "\"\xC3\xA9\".charCodeAt(0)", 1, 0, 233);
    check("escapes", MJ_BYTE, "\"\\x41\\n\".charCodeAt(t)", 1, 1, 10);
    check("Math.", MJ_BYTE, "Math.floor(Math.sin(t)*100)", 1, 1, 84);
    check("ternary", MJ_BYTE, "t>5?t<10?1:2:3", 1, 7, 1);
    check("comma global", MJ_BYTE, "(a=t*2, a+1)", 1, 5, 11);
    check("power", MJ_BYTE, "2**3**2", 1, 0, 512);
    check(">>>", MJ_BYTE, "-1>>>28", 1, 0, 15);
    check("<< 33", MJ_BYTE, "1<<33", 1, 0, 2);
    check("int32", MJ_BYTE, "(t*1e6)|0", 1, 5000, 705032704);
    check("comments", MJ_BYTE, "t /* c */ + 1 // end", 1, 1, 2);
    check("float", MJ_FLOAT, "sin(t/10)", 1, 5, 0.479425538604203);
    check("text * 2", MJ_BYTE, "'12'*2", 1, 0, 24);
    check("== ===", MJ_BYTE, "('5'==5)+('5'===5)*2", 1, 0, 1);
    check("past the end", MJ_BYTE, "[1,2][5]+1", 1, 0, NAN);
    check("max min", MJ_BYTE, "max(1,5,3)+min(4,2)", 1, 0, 7);
    check("list in formula", MJ_BYTE, "t*[1,2,3][t>>1&3]", 1, 3, 6);
    check("parse error", MJ_BYTE, "t*(", 1, 0, NAN);
    check("unknown name", MJ_BYTE, "foo+1", 1, 0, NAN);
    check("funcbeat", MJ_FUNC, "return function(time){ return time*2 }", 1, 0.25, 0.5);
    check("auto = func", MJ_AUTO, "return function(time){ return time*2 }", 1, 0.25, 0.5);
    check("for + lists", MJ_FUNC, "var a=[1,2,3]; var s=0; for (var i=0;i<a.length;i++) s+=a[i]; return t=>s*t+a.length", 1, 2, 15);
    check("object ||", MJ_FUNC, "var d={36: x=>x+1, 'k': 5}; return function(t){ return (d[36]||d[42])(t) + d.k }", 1, 1, 7);
    check("hoisting", MJ_FUNC, "return function(t){ return fib(t) }; function fib(n){ return n<2?n:fib(n-1)+fib(n-2) }", 1, 10, 55);
    check("state", MJ_FUNC, "var c=0; return function(t){ c+=2; c++; return c }", 2, 0, 6);
    check("map reduce", MJ_FUNC, "var a=[1,2,3].map(v=>v*v); return t=>a.reduce((s,v)=>s+v,0)+t", 1, 1, 15);
    check("Uint8Array", MJ_FUNC, "var b=new Uint8Array(2); return t=>{ b[0]=t; return b[0] }", 1, 300, 44);
    check("text + number", MJ_FUNC, "var s='ab'+1; return t=>s.length", 1, 0, 3);
    check("for of", MJ_FUNC, "var s=0; for (var v of [1,2,3]) s+=v; return t=>s", 1, 0, 6);
    check("while break", MJ_FUNC, "return t=>{ var s=0,i=0; while(true){ i++; if(i>10) break; if(i%2) continue; s+=i } return s }", 1, 0, 30);
    check("objects", MJ_FUNC, "var o={}; o.a=[1,[2,3]]; o['b']=o.a[1][1]; return t=>o.b+o.a.length", 1, 0, 5);
    check("outer variable", MJ_FUNC, "return function(t){ var k=3; var f=v=>v*k; return f(t) }", 1, 2, 6);
    check("keep scratch", MJ_FUNC, "var g; return t=>{ g=[t,t+1]; return g[1] }", 3, 5, 6);
    check("endless loop", MJ_FUNC, "return t=>{ while(1){} }", 1, 0, NAN);
    check("endless calls", MJ_FUNC, "function f(n){return f(n+1)} return t=>f(0)", 1, 0, NAN);
    check("deep ( )", MJ_BYTE, "((((((((((((((((((((t))))))))))))))))))))+1", 1, 1, 2);
    // a Bytebeat Studio MIDI song: the C way and the slow way (the same code with one 0 more) must agree
    char err[100];
    mj_t *a = mj_load(MIDI_TEST, strlen(MIDI_TEST), MJ_AUTO, 8000, err, sizeof(err));
    char *slow_code = malloc(sizeof(MIDI_TEST) + 4);
    strcpy(slow_code, MIDI_TEST);
    char *z = strstr(slow_code, "* 0.22;");
    if (z) memmove(z + 7, z + 6, strlen(z + 6) + 1), z[6] = '0';   // "* 0.22;" -> "* 0.220;"
    mj_t *b = mj_load(slow_code, strlen(slow_code), MJ_AUTO, 8000, err, sizeof(err));
    free(slow_code);
    bool ok = a && b && mj_native(a) && !mj_native(b);
    double worst = 0;
    for (double t = 0; ok && t < 2.2; t += 0.0123)
    {
        if (t > 0.5 && t < 1.2) continue;   // (drums with random noise)
        double x = mj_sample(a, t), y = mj_sample(b, t);
        if (fabs(x - y) > worst) worst = fabs(x - y);
    }
    if (worst > 2e-4) ok = false;   // (the C way uses float math)
    printf("MJTEST %s %-22s native %d/%d, biggest difference %.3g %s\n", ok ? "ok  " : "FAIL", "MIDI song", a ? mj_native(a) : -1,
           b ? mj_native(b) : -1, worst, a ? mj_info(a) : err);
    if (!ok) fails++;
    if (a)
    {
        int64_t t0 = now_us();
        for (int i = 0; i < 48000; i++) mj_sample(a, i / 48000.0);
        printf("MJTEST info MIDI 1 s of sound (48000/s): %d ms (C way)\n", (int)((now_us() - t0) / 1000));
    }
    if (b)
    {
        int64_t t0 = now_us();
        for (int i = 0; i < 2205; i++) mj_sample(b, i / 22050.0);
        printf("MJTEST info MIDI 0.1 s of sound: %d ms (slow way)\n", (int)((now_us() - t0) / 1000));
    }
    mj_free(a);
    mj_free(b);
    // a sound file as text (how the Studio makes them): 1 million letters
    const int N = 1000000;
    char *big = BIG_ALLOC(N * 2 + 64);
    if (big)
    {
        int p = 0, want = -1;
        big[p++] = '"';
        for (int i = 0; i < N; i++)
        {
            int c = 1 + (i * 7) % 255;
            if (c == 10 || c == 13) c = 11;
            if (c == 34 || c == 92) c++;
            if (i == 123457) want = c;
            if (c < 128) big[p++] = c;
            else { big[p++] = 0xC0 | (c >> 6); big[p++] = 0x80 | (c & 63); }
        }
        p += sprintf(big + p, "\".charCodeAt(t %% %d)", N);
        int64_t t0 = now_us();
        mj_t *m = mj_load(big, p, MJ_AUTO, 8000, err, sizeof(err));
        int load_ms = (int)((now_us() - t0) / 1000);
        double got = m ? mj_sample(m, 123457 + N) : NAN;
        bool okb = m && got == want;
        printf("MJTEST %s %-22s got %g want %d, loaded in %d ms %s\n", okb ? "ok  " : "FAIL", "sound as text", got, want, load_ms, m ? "" : err);
        if (!okb) fails++;
        if (m)
        {
            t0 = now_us();
            for (int i = 0; i < 8000; i++) mj_sample(m, i);
            printf("MJTEST info sound as text, 1 s: %d ms\n", (int)((now_us() - t0) / 1000));
        }
        mj_free(m);
        BIG_FREE(big);
    }
    {
        const char *f = "t*(t>>5|t>>8)";
        mj_t *m = mj_load(f, strlen(f), MJ_BYTE, 8000, err, sizeof(err));
        int64_t t0 = now_us();
        for (int i = 0; m && i < 8000; i++) mj_sample(m, i);
        printf("MJTEST info bytebeat 1 s: %d ms\n", (int)((now_us() - t0) / 1000));
        mj_free(m);
    }
    printf("MJTEST done: %d failed\n", fails);
    return fails;
}
