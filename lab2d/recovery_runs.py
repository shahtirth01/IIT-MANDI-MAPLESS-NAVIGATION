from long_run import batch

if __name__=='__main__':
    batch([(k,d,s,p) for s in (7,163) for k,d,p in [
        ('pocket',7,'full'),('wall',7,'full'),('pair',7,'rear'),
        ('pocket',7,'blind'),('triple',7,'slip'),('weave',10,'full'),
        ('triple',10,'rear')]]+[('pair',7,41,p) for p in ('loss','forward')],
        'recovery',True)
    batch([('triple',7,s,'slip') for s in (7,163,449)]
          + [('pocket',7,163,'full'),('weave',10,163,'full'),('triple',10,163,'rear')],
          'robust','robust')
    batch([('pocket',7,449,'blind'),('pocket',7,449,'full'),('wall',7,449,'full'),
           ('pair',7,449,'rear'),('pair',7,449,'forward'),('pair',7,449,'loss')],
          'robust_fresh','robust')
