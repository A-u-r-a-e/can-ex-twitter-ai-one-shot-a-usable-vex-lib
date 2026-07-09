## Can Ex-Twitter-AI one-shot a usable VEX lib?

This repo lets you decide the answer to a question that absolutely zero people have asked:

In a single (two) prompts, can we get Grok 4.5 to generate a usable template for VEX autons?

Why did I do this again? No idea.

However, Opus 4.8 is kind of expensive, and it's output was ngl not too bad for a "one-shot," whatever that means when you're using Claude Code.

But now, what if we try an external model, Grok 4.5, rumored to be better than 4.8??

The results are... walmart okapi.

I am pretty certain that no one on this planet in VEX runs triple-rotation odometry anymore due to tech like distance sensors and whatnot being so good. Thus, this "lib" is outright unusable.

Sure you can go tweak it and make it work but at that point you might as well just write your own.
Or you could just use... LEMLIB or MY OWN LIB or EZ-TEMPLATE. All three are great. No self-promo at all.

Additionally, my own lib's custom path follower, through some insane experiments, is now definitely better than what your "RAMSETE" can do (i promise i don't use ramsete as the feedforward layer trust).

For a few more technical notes about this "template":
- the odometry is pre-pilons, which is a metaphor for "mid"
- like i said before, the odom in this one demands three rotation sensors, which is nonexistent in the modern meta
- the turn-to-point is implemented poorly
- the syntax seems very pythonic. this is literally c++
- many choices in this implementations, including naming, are strikingly similar to LemLib

The conclusion is: these models are pretty darn good at spitting out aesthetic code, but a lot of the time the code they produce isn't very good. If you are good at prog, you already know this. If you aren't, go learn, or just use Lemlib and do the math stuff.

## Model Output Notes

Costed me a grand total of $0.87 USD in API costs.
Took a total of 8m 10s.
