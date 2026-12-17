"""Native ARM32 mark-loop alternatives for a single pinned source revision."""

VARIANTS = {
    'base': '',
    'bounds': 'bounds',
    'core': 'push bounds',
    'forward': 'push bounds index simple',
    'straight': 'push bounds simple',
    'pinned': 'push bounds once',
    'local': 'push bounds local',
    'linear': 'push bounds simple once',
    'direct': 'push bounds index simple once',
    'refill': 'push bounds refill once',
    'inputs': 'push bounds noback noscan',
    'reuse': 'push bounds descr',
    'resident': 'push bounds once descr',
    'scan': 'push bounds simple once descr',
    'length': 'push bounds noback',
    'range': 'bounds once',
}


def replace_one(text, before, after):
    assert text.count(before) == 1, before
    return text.replace(before, after)


def variant(options, mark, pmark, hdrs):
    opt = set(options.split())
    if 'push' in opt:
        pmark = replace_one(pmark, '    {\n      mse *next = mark_stack_top + 1;',
                            '#endif\n#if defined(ARM32) || defined(ESCARGOT_USE_32BIT_IN_64BIT)\n'
                            '    {\n      mse *next = mark_stack_top + 1;')
    if 'bounds' in opt:
        lower = '  ptr_t least_ha = (ptr_t)GC_least_plausible_heap_addr;'
        upper = '  ptr_t greatest_ha = (ptr_t)GC_greatest_plausible_heap_addr;'
        limits = ('\n  word low = ADDR(least_ha) + 1;'
                  '\n  word span = ADDR_LT(least_ha, greatest_ha) ? ADDR(greatest_ha) - low : 0;')
        for pair in (lower + '\n' + upper, upper + '\n' + lower):
            mark = mark.replace(pair, pair + limits, 1)
        for q in ['q', 'deferred']:
            mark = mark.replace(f'ADDR_LT(least_ha, {q}) && ADDR_LT({q}, greatest_ha)',
                                f'ADDR({q}) - low < span')
    if 'simple' in opt:
        guard = '#if !defined(SMALL_CONFIG) && !(defined(E2K) && defined(USE_PTR_HWTAG))'
        assert mark.count(guard) == 2
        mark = mark.replace(guard, '#if !defined(ARM32)')
    if 'noscan' in opt:
        mark = mark.replace('PREFETCH(current_p + PREF_DIST * CACHE_LINE_SIZE);', '')
    if 'index' in opt:
        start = hdrs.index('#define HC_GET_HDR(p, hhdr, source)')
        end = hdrs.index('typedef struct bi {', start)
        hdrs = hdrs[:start] + r'''#define HC_GET_HDR(p, hhdr, source)                                  \
  {                                                                \
    hhdr = HDR(p);                                                 \
    if (UNLIKELY(IS_FORWARDING_ADDR_OR_NIL(hhdr) || HBLK_IS_FREE(hhdr))) { \
      hhdr = HEADER_CACHE_MISS(p, HCE(p), source);                 \
      if (hhdr == NULL)                                            \
        break;                                                     \
    }                                                              \
  }

''' + hdrs[end:]
    if 'refill' in opt:
        assert 'index' not in opt
        hdrs = replace_one(hdrs, '    } else {                                       \\\n      hhdr = HEADER_CACHE_MISS(p, hce, source);',
                           r'''    } else if (!IS_FORWARDING_ADDR_OR_NIL((hhdr = HDR(p))) \
               && !HBLK_IS_FREE(hhdr)) {                    \
      hce->block_addr = ADDR(p) >> LOG_HBLKSIZE;            \
      hce->hce_hdr = hhdr;                                  \
    } else {                                                \
      hhdr = HEADER_CACHE_MISS(p, hce, source);''')
    if 'once' in opt or 'local' in opt:
        # Resolve the thread-local table once. Compare a C spill with a register.
        at = 'index' in opt
        obj = 'GC_top_index' if at else 'GC_hdr_cache'
        typ = 'bottom_index *' if at else 'hdr_cache_entry'
        name = 'table' if at else 'hdr_cache'
        args = ('hdr_cache_entry *const hdr_cache = GC_hdr_cache; ' if at else '')
        if 'local' in opt:
            args += f'{typ} *volatile saved_base = {obj}; {typ} *const {name} = saved_base'
        else:
            args += f'{typ} *{name} = {obj}; __asm__("" : "+r" ({name}))'
        hdrs = replace_one(hdrs, 'DECLARE_HDR_CACHE hdr_cache_entry *const hdr_cache = GC_hdr_cache',
                            'DECLARE_HDR_CACHE ' + args)
        if at:
            hdrs = replace_one(hdrs, 'hhdr = HDR(p);',
                                'hhdr = HDR_FROM_BI(table[ADDR(p) >> (LOG_BOTTOM_SZ + LOG_HBLKSIZE)], p);')
    if 'noback' in opt:
        mark = mark.replace('PREFETCH(limit - PREF_DIST * CACHE_LINE_SIZE);', '')
    if 'descr' in opt:
        pmark = replace_one(pmark, '  if (!IS_PTRFREE(hhdr)) {',
                            '  word encoded = hhdr->hb_descr;\n  if (encoded != 0) {')
        pmark = pmark.replace('next->mse_descr = hhdr->hb_descr;', 'next->mse_descr = encoded;')
    return mark, pmark, hdrs
