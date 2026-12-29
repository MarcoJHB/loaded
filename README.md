# Loaded

Gym and cardio training log. A plain web app with no build step and no server.

## Put it online with GitHub Pages
1. Upload these files to the root of a repository.
2. Settings > Pages > Deploy from a branch > `main`, `/ (root)`.
3. Open the Pages address in Chrome on your phone and tap **Install on this phone**.

## Your data
Workouts are stored only on the phone, never in this repository. Uninstalling the app or clearing Chrome's site data can delete them, so use Settings > Full backup now and then.

## Exercise animations
`rep/` draws small 3D animations live, with no video or model files. `rep/exercises.js` holds the movements: each is a few key poses, tagged with the exercise id from `index.html`. Exercises without one show a drawing.

## Credits
Exercise drawings come from Workout Guide by Bryl Lim, based on Everkinetic, under CC BY-SA 4.0. See `img/CREDITS.md`.
