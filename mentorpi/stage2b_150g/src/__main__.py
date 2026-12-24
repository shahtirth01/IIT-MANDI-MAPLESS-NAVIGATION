import sys
if '--guard' in sys.argv[1:]:
    sys.argv.remove('--guard')
    from route_guard import main
    main()
else:
    from avoid import AvoidTrial
    from robot import main
    main(trial=AvoidTrial(automatic=True))
