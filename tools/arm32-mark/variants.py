"""Native ARM32 mark-loop alternatives for a single pinned source revision."""

VARIANTS = {
    'base': '',
    'push': 'push',
    'bounds': 'bounds',
    'index': 'index',
    'late': 'late',
    'simple': 'simple',
    'core': 'push bounds',
    'indexed': 'push bounds index',
    'queued': 'push bounds index late',
    'forward': 'push bounds index simple',
    'sparse': 'push bounds index simple gaps',
    'compact': 'push bounds index simple gaps late',
    'cached': 'push bounds simple gaps',
    'no_stream': 'push bounds index simple gaps noscan',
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
    if 'gaps' in opt:
        mark = replace_one(mark, '''          if ((descr & SIGNB) == 0)
            continue;''',
                           '''          unsigned skip = (unsigned)__builtin_clz((unsigned)descr);
          current_p += PTRS_TO_BYTES(skip);
          descr <<= skip;''')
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
    if 'late' in opt:
        for x in ('q', 'deferred'):
            mark = mark.replace(f'PREFETCH({x});', '')
        pmark = replace_one(pmark, '    hdr *my_hhdr;', '    mse *prev_top = mark_stack_top; \\\n    hdr *my_hhdr;')
        pmark = replace_one(pmark, '  } while (0)\n\n/* Set mark bit, exit',
                            '    if (ADDR_LT((ptr_t)prev_top, (ptr_t)mark_stack_top)) PREFETCH(current); \\\n  } while (0)\n\n/* Set mark bit, exit')
    return mark, pmark, hdrs
