        struct FCreditEntry
        {
            const TCHAR* Tag;
            const TCHAR* License;
            const TCHAR* Title;
            const TCHAR* Author;
            const TCHAR* Source;
            const TCHAR* Note;
        };
        const FCreditEntry Entries[] = {
            {TEXT("CIRCUIT"), TEXT("CC BY 4.0"),
             TEXT("Silverstone Circuit 2024 Layout"),
             TEXT("Dave Love SketchFab (@Tyler_Dave)"),
             TEXT("sketchfab.com/models/bbaf4b12d5244c76998fd44f771fc0b3"),
             TEXT("Resampled 5.891 km GP centerline, flattened driving plane, rebuilt materials, kerbs & FIA splits.")},
            {TEXT("VEHICLE  ·  GT3"), TEXT("CC BY 4.0"),
             TEXT("Porsche 911 GT3 R (992)"),
             TEXT("toddeppe (base: MattDoesBlender)"),
             TEXT("sketchfab.com/3d-models/porsche-992-gt3r-rexy-858bfc7639cd44d2bc0f9c1963d00161"),
             TEXT("AO Racing #80 Rexy livery, 2.519 m 39/61 rear-engine normalization, 58 mm FIA stance & multi-LODs.")},
            {TEXT("VEHICLE  ·  GT3"), TEXT("CC BY 4.0"),
             TEXT("Lamborghini Huracan GT3"),
             TEXT("toddeppe"),
             TEXT("sketchfab.com/models/96b91c8d81ba4152bb4c7e3c0e59a110"),
             TEXT("Iron Dames #83 livery, 2.65 m wheelbase normalization, PBR clear-coat remapping & GT3 profile.")},
            {TEXT("VEHICLE  ·  EV"), TEXT("CC BY 4.0"),
             TEXT("Xiaomi SU7 (Ultra Adaptation)"),
             TEXT("Mona x Supercars (inferred source)"),
             TEXT("sketchfab.com/models/ca2cda599f5341068c992c9f44551bf9"),
             TEXT("Simplified cabin, project PBR materials, Ultra carbon wing, calipers, yellow paint & twin stripes.")},
            {TEXT("ENVIRONMENT"), TEXT("CC BY 4.0"),
             TEXT("Parkland Trees & Trackside Props"),
             TEXT("evolveduk, sattorov-murodjon, massive-graphisme, ZiemniaQ, Miguel Teixeira, Loic, FrodoUndead"),
             TEXT("Sketchfab CC BY 4.0  (see CREDITS.md & Docs/TrackUpgrade/SketchfabAssets.md)"),
             TEXT("Beech & English oak Nanite trees, tyre walls, traffic cones, fire extinguishers & hay bales.")},
            {TEXT("AUDIO  ·  V10"), TEXT("CC BY 3.0"),
             TEXT("Lamborghini Huracan 5.2L V10 Engine & Exhaust"),
             TEXT("Auto-chippen.nl (chiptuning), FiExhaust (YouTube)"),
             TEXT("Wikimedia Commons  (see CREDITS.md & Tools/Audio/BuildAudioBank.py)"),
             TEXT("Extracted, pitch-stabilized multi-RPM seamless loops & shift/overrun transients for Huracan GT3.")}
        };
