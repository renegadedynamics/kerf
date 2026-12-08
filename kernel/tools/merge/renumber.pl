#!/usr/bin/perl
# Renumbers placeholder decisions (numbers >= 5000, written by unit branches) to continue after the highest real
# number, in file order: docs/decisions.md, then the fragments in docs/decisions.d/ by name (decision 2479). Rewrites
# "decision N" / "decisions N" references to them in the kernel's, the modelling layer's and the sketching package's
# docs, sources, tests (with the tests' .txt snapshots) and change fragments, and the READMEs.
#
# Usage: perl renumber.pl [--dry-run] [--literals-checked] <kernel root> [floor]
#   --dry-run (-n)      prints the numbering, the Oracle keys it would change and the files it would rewrite, and
#                       writes nothing; exits 2 on anything it would refuse
#   --literals-checked  passes the check on string literals in files of hashed known differences (below), once each
#                       has been checked by hand
#   floor               placeholders are numbered after the larger of this tree's highest real number and the floor,
#                       so a branch can number past another branch's decisions
#
# What is a placeholder: a heading "N. " in decisions.md or a decisions.d fragment with N >= 5000. Nothing else
# makes a number a placeholder; a reference is rewritten only when it names one, or a stale citation (next).
#
# The numbering history (decision-map.txt, then decision-map.d/*.txt, latest last) maps earlier placeholders to the
# real numbers they were given. Placeholders are reused across units, so its keys are ambiguous: it is applied only
# to stale citations of decisions already numbered, a reference to a number >= 5000 that is not a placeholder heading
# in this tree and whose latest mapping is a real heading here, outside decisions.md (the record quotes old
# placeholders as history, "named decision 2763, was 32710", which must stay). Keys below 5000 (placeholders under a former
# threshold, 4001 to 4809) are never applied, so a real number is never rewritten through the history.
#
# Refuses (exit 2, naming each, writing nothing) when:
#   - a placeholder heading is also a key in the history: a citation of it from a tree without its heading would be
#     silently made the old decision (give the lane numbers the history lacks; every key is below 39004 today);
#   - a number is headed twice: one placeholder in two lanes' fragments (or twice in one), or a real number doubled;
#   - an Oracle known difference, listed by the hash of its text (tests/Shared/KnownDifferences.cs, decision 2994),
#     names a renumbered decision in its comment but the comment's words don't hash to its key, so it can't be re-keyed;
#   - a string literal in a file of hashed known differences names a renumbered decision and no re-keyed difference
#     names its new number (the text may be hashed: check it, then pass --literals-checked).
# A known difference whose comment's words (the comment lines just above its key, or their last few, joined by single
# spaces) hash to its key, and which name a renumbered decision, gets the new number in its comment and the hash of the
# new words as its key: the 0.10.0 release had to re-key 77 of them by hand (d4af7451b, decision 2997).
# References to numbers >= 5000 left after it (a placeholder of a lane not in this tree, or a typo) are printed, LEFT.
use strict;
use warnings;
use File::Find;
use Digest::SHA qw(sha256_hex);
$| = 1;

my ($dry, $literalsChecked) = (0, 0);
my @args;
for (@ARGV) {
    if ($_ eq '--dry-run' || $_ eq '-n') { $dry = 1; }
    elsif ($_ eq '--literals-checked') { $literalsChecked = 1; }
    elsif (/^-/) { die "renumber.pl: unknown option $_\n"; }
    else { push @args, $_; }
}
my $usage = "usage: renumber.pl [--dry-run] [--literals-checked] <kernel root> [floor]\n";
my $root = shift @args or die $usage;
my $floor = shift(@args) // 0;
die $usage if @args || $floor !~ /^\d+$/;
my $threshold = 5000;

sub rel { my ($f) = @_; (my $r = $f) =~ s{^\Q$root\E/}{}; return $r; }
sub slurp { my ($f) = @_; local $/; open my $h, '<:raw', $f or return undef; my $t = <$h>; close $h; return $t; }

my @errors;
my $file = "$root/docs/decisions.md";
my @decisionFiles = ($file, sort glob("$root/docs/decisions.d/*.md"));

# Every heading, and where it is
my $max = 0;
my (%where, @headings);
for my $f (@decisionFiles) {
    open my $in, '<:raw', $f or next;
    while (<$in>) {
        next unless /^(\d+)\. /;
        push @{$where{$1}}, rel($f) . ":$.";
        if ($1 < $threshold) { $max = $1 if $1 > $max; } else { push @headings, $1; }
    }
    close $in;
}
for my $n (sort { $a <=> $b } keys %where) {
    next unless @{$where{$n}} > 1;
    push @errors, ($n >= $threshold ? "placeholder" : "decision") . " $n is headed " . scalar(@{$where{$n}}) . " times: "
        . join(", ", @{$where{$n}}) . ($n >= $threshold ? " (two lanes share a placeholder: renumber one lane's)" : "");
}
$max = $floor if $floor > $max;
my $next = $max + 1;
my %new;
for (@headings) { $new{$_} = $next++ unless exists $new{$_}; }

# The history: each key's latest mapping, and where it is
(my $dir = __FILE__) =~ s/[^\/\\]+$//;
my (%hist, %histAt);
for my $h ("${dir}decision-map.txt", sort { ($a =~ /(\d+)\.txt$/)[0] <=> ($b =~ /(\d+)\.txt$/)[0] } glob("${dir}decision-map.d/*.txt")) {
    open my $hh, '<:raw', $h or next;
    (my $name = $h) =~ s{^.*?(decision-map)}{$1};
    while (<$hh>) {
        next unless /^(\d+) (\d+)\r?$/;
        $hist{$1} = $2;
        $histAt{$1} = "$name:$.";
    }
    close $hh;
}
for my $n (sort { $a <=> $b } keys %new) {
    push @errors, "placeholder $n ($where{$n}[0]) is a key in the numbering history ($histAt{$n}: $n -> $hist{$n}): a "
        . "citation of it where its heading is absent would become decision $hist{$n}; give it a number the history lacks"
        if exists $hist{$n};
}

# The mapping applied to references: the placeholders here, then stale citations through the history
my %map = %new;
my $stale = 0;
for my $k (keys %hist) {
    next if $k < $threshold || exists $map{$k};
    next unless exists $where{$hist{$k}} && $hist{$k} < $threshold;
    $map{$k} = $hist{$k};
    $stale++;
}

# Every number in a reference list, "decision N", "decisions N, M and P–Q", by the mapping given (all of it by default)
my $refList = qr/\b([Dd]ecisions?\s+\d+(?:\s*(?:,|and|–|-|to)\s*\d+)*)/;
my $refs = sub {
    my ($t, $m) = @_;
    $m //= \%map;
    $t =~ s{$refList}{
        my $l = $1; $l =~ s/(\d+)/exists $m->{$1} ? $m->{$1} : $1/ge; $l
    }ge;
    return $t;
};

# A decisions file's headings and references. decisions.md, the record, only by this tree's placeholders: it quotes old
# placeholders as history ("the kept walls' text names decision 2763, was 32710"), which a stale citation's mapping spoils
my $rewrite = sub {
    my ($text, $m) = @_;
    $text =~ s/^(\d+)\. /exists $m->{$1} ? "$m->{$1}. " : "$1. "/gme;
    return $refs->($text, $m);
};

# Oracle known differences: a line `["<16 hex>"] = cause` or `["<16 hex>*N"] = cause`, its words in the comment above
my $kdKey = qr/^(\s*\[")([0-9A-F]{16})((?:\*\d+)?"\]\s*=)/;
sub kdHash { return uc substr(sha256_hex($_[0]), 0, 16); }
my (@rekeyed, %rekeyedNumbers, @literals);
my $rekey = sub {
    my ($f, $text) = @_;
    return $text unless $text =~ /^\s*\["[0-9A-F]{16}(?:\*\d+)?"\]\s*=/m;
    my @lines = split /\n/, $text, -1;
    for my $i (0 .. $#lines) {
        if ($lines[$i] !~ m{^\s*//} && $lines[$i] =~ /"/) {
            # a string literal naming a mapped decision: its text may be hashed
            while ($lines[$i] =~ /"((?:[^"\\]|\\.)*)"/g) {
                my $lit = $1;
                while ($lit =~ /$refList/g) {
                    my $l = $1;
                    push @literals, [rel($f) . ":" . ($i + 1), $_, $map{$_}] for grep { exists $map{$_} } ($l =~ /(\d+)/g);
                }
            }
        }
        next unless $lines[$i] =~ $kdKey;
        my $key = $2;
        my $j = $i;
        $j-- while $j > 0 && $lines[$j - 1] =~ m{^\s*//};
        my (@content, @start);
        for my $k ($j .. $i - 1) {
            $lines[$k] =~ m{^\s*//\s*(.*?)\s*$};
            push @content, $1;
            push @start, $-[1];
        }
        # the words hashed: the whole comment, or its last lines (an aside may come before them)
        my $s;
        for my $k (0 .. $#content) {
            if (kdHash(join ' ', @content[$k .. $#content]) eq $key) { $s = $k; last; }
        }
        my $all = join ' ', @content;
        if (!defined $s) {
            push @errors, "known difference [$key] at " . rel($f) . ":" . ($i + 1) . " names a renumbered decision in its "
                . "comment, whose words don't hash to its key: re-key it by hand from a KERF_KNOWN_WRITE=1 run"
                if $refs->($all) ne $all;
            next;
        }
        my $words = join ' ', @content[$s .. $#content];
        my $newWords = $refs->($words);
        next if $newWords eq $words;
        # each number to change, by its place in the joined words, back to its line and column
        my @offset;
        my $pos = 0;
        for my $k ($s .. $#content) { $offset[$k] = $pos; $pos += length($content[$k]) + 1; }
        my @spans;
        while ($words =~ /$refList/g) {
            my ($at, $l) = ($-[1], $1);
            while ($l =~ /(\d+)/g) {
                push @spans, [$at + $-[1], length $1, $map{$1}] if exists $map{$1};
            }
        }
        for my $span (sort { $b->[0] <=> $a->[0] } @spans) {
            my ($at, $len, $to) = @$span;
            my ($k) = grep { $offset[$_] <= $at && $at < $offset[$_] + length($content[$_]) } $s .. $#content;
            substr($lines[$j + $k], $start[$k] + $at - $offset[$k], $len) = $to;
            $rekeyedNumbers{$to} = 1;
        }
        my @check = map { $lines[$j + $_] =~ m{^\s*//\s*(.*?)\s*$}; $1 } $s .. $#content;
        if (join(' ', @check) ne $newWords) {
            push @errors, "known difference [$key] at " . rel($f) . ":" . ($i + 1) . ": its comment couldn't be renumbered in place";
            next;
        }
        my $newKey = kdHash($newWords);
        $lines[$i] =~ s/$kdKey/$1$newKey$3/;
        push @rekeyed, rel($f) . ":" . ($i + 1) . " [$key] -> [$newKey]";
    }
    return join "\n", @lines;
};

my %isDecisions = map { $_ => 1 } @decisionFiles;
my @files;
my @dirs = (map({ "$root/$_" } qw(docs src tests tools samples benchmarks changelog.d)),
            map({ "$root/../modeling/$_" } qw(docs src tests changelog.d)),
            map({ "$root/../sketching/$_" } qw(docs src tests changelog.d)));
find(sub {
         push @files, $File::Find::name
             if -f && (/\.(md|cs|csproj|props|targets|ps1|py|cpp|sh|sed)$/ || (/\.txt$/ && $File::Find::name =~ m{/tests/}))
                && $File::Find::name !~ m{/(bin|obj|node_modules)/};
     },
     grep { -d } @dirs);
# The READMEs, and the files at each package's top level (Directory.Build.props, notices)
push @files, grep { -f } "$root/../README.md";
for my $package (qw(kernel modeling sketching)) {
    push @files, grep { -f && /\.(md|props|targets)$/ } glob("$root/../$package/*");
}
my (%out, %left);
for my $f (@files) {
    my $old = slurp($f);
    next unless defined $old;
    my $new = $isDecisions{$f} ? $rewrite->($old, $f eq $file ? \%new : \%map) : $refs->($f =~ /\.cs$/ ? $rekey->($f, $old) : $old);
    $out{$f} = $new if $new ne $old;
    while ($new =~ /$refList/g) {
        my $l = $1;
        $left{$_}{rel($f)} = 1 for grep { $_ >= $threshold && !($f eq $file && exists $hist{$_}) } ($l =~ /(\d+)/g);
    }
}
for my $lit (@literals) {
    my ($at, $from, $to) = @$lit;
    next if $rekeyedNumbers{$to} || $literalsChecked;
    push @errors, "the string literal at $at names decision $from (to become $to) in a file of hashed known differences, and "
        . "no re-keyed difference names $to: if that text is hashed, its keys change; check it, then pass --literals-checked";
}

my @given = sort { $a <=> $b } values %new;
my $mapping = join(", ", map { "$_->$new{$_}" } sort { $a <=> $b } keys %new);
if ($dry) {
    print "renumber.pl --dry-run: numbering after $max" . ($floor ? " (floor $floor)" : "") . ", "
        . scalar(keys %new) . " placeholders:\n";
    print "  $_ -> $new{$_}  ($where{$_}[0])\n" for sort { $new{$a} <=> $new{$b} } keys %new;
    print "history keys (>= $threshold) applied to stale citations of numbered decisions: $stale\n";
    print @rekeyed ? "Oracle known differences re-keyed:\n" : "no Oracle known difference re-keyed\n";
    print "  $_\n" for @rekeyed;
    print "files it would rewrite: " . scalar(keys %out) . "\n";
    print "  " . rel($_) . "\n" for sort keys %out;
}
for my $n (sort { $a <=> $b } keys %left) {
    my @in = sort keys %{$left{$n}};
    print STDERR "LEFT decision $n, not renumbered (no placeholder here, no numbered decision in the history), in "
        . join(", ", @in[0 .. ($#in < 4 ? $#in : 4)]) . (@in > 5 ? " and " . (@in - 5) . " more" : "") . "\n";
}
if (@errors) {
    print STDERR "renumber.pl: REFUSED, nothing written:\n";
    print STDERR "  $_\n" for @errors;
    exit 2;
}
exit 0 if $dry;

for my $f (sort keys %out) { open my $o, '>:raw', $f or die "$f: $!"; print $o $out{$f}; close $o; }
if (%new) {
    mkdir "${dir}decision-map.d";
    open my $ha, '>', "${dir}decision-map.d/$given[0].txt" or die $!;
    print $ha "$_ $new{$_}\n" for sort { $a <=> $b } keys %new;
    close $ha;
}
print STDERR "re-keyed $_\n" for @rekeyed;
print "$mapping\n";
