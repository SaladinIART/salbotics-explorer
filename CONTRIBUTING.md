# Tell us what happened

Explorer 6 has never been built, and the lessons have never been tried by a class. **A failed try is the most useful thing you
can send.** You need no code for it.

| You did | Send |
|---|---|
| You started the simulator, or it refused | [Start report](../../issues/new?template=start.yml): your system and the last lines on the screen |
| You taught or did a lesson | [Lesson report](../../issues/new?template=lesson.yml): the time it took and where people got stuck. **No student names, no photos of students** |
| You measured a real part (a tyre, a motor, a servo) | [Measurement](../../issues/new?template=measurement.yml): the numbers, also if they are bad for the design |
| You found a mistake in a page, a sum or the CAD | An ordinary issue with the page and the line |

**For code:** run `python start.py --check`, then the tests in [README.md](README.md). A change that fails a pass limit is not
fixed by moving the limit: that needs an entry in [docs/DECISIONS.md](docs/DECISIONS.md). Every number carries its label
([docs/EVIDENCE.md](docs/EVIDENCE.md)).

Do not send personal details, passwords or anything you may not share: everything here is public.
